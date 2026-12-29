# Results

## Scripted lift and retention

**Neither tool retained the ring on A or B.** Both tools engaged the outer flank, then lost contact within the first 11 ms of a 120 ms lift. The ring stayed in the groove. We stopped before second-arm capture.

| Video | Source | Tool rise | Last load | Retention | Outcome | Valid trials |
|---|---|---:|---:|---:|---|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-2777ab6833cb.mp4) | [a0a98c1](https://github.com/xeroxandrew/o-ring/commit/a0a98c19c827060df19a232c62080bcdcdcafebb) | 1.510 mm | 188 ms | 0 ms | slip | 8 / 8 |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-b-b2e1cbf004f6.mp4) | [7456b9f](https://github.com/xeroxandrew/o-ring/commit/7456b9f85a96b73120ec3ab802aa5a741d028cde) | 1.510 mm | 189 ms | 0 ms | slip | 8 / 8 |
| [A · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-a-d22eb6f4a219.mp4) | [f323ef3](https://github.com/xeroxandrew/o-ring/commit/f323ef3a32830b1f0e2fb30d601f1976942e7200) | 1.512 mm | 190 ms | 0 ms | slip | 8 / 8 |
| [B · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-b-ce7a2929fe36.mp4) | [7f2486e](https://github.com/xeroxandrew/o-ring/commit/7f2486edefb6c94138539d438fe1ca1ce44d525a) | 1.512 mm | 190 ms | 0 ms | slip | 7 / 8 |

Tool rise is the change in tip height between 180 and 400 ms. Last load is the last 1 ms sample above 0.1 µN. The [C++ trial](src/simulation/extraction.cpp) checks retention every physics step. The ring must stay at least 0.5 mm above its starting height while loaded for the full 100 ms hold and lose at most 0.1 mm relative to the tip. A valid trial can end in a slip.

The four nominal strokes reproduced after reset. All used the same [C++ sources](https://github.com/xeroxandrew/o-ring/commit/0af3ad48d5a319682b39b1e63ce2832b9bc48ead) and passed all 13 CTests. The upward reaction reached about 0.33 mN in the sampled traces and quickly disappeared. Across the lift sweeps the largest loaded rise was below 0.021 µm. The 5 µm contact tolerance precludes resolving a lift that small. The [refinement check](PLAN.md#scripted-lift-and-retention) compares forces and outcomes in this regime.

**One of 32 lift cases failed the contact checks.** Moving the probe contact radius 50 µm outward on B triggered two unintended rigid-contact steps. Peak normal load on the ring reached 14.0 mN and overlap reached 3.45 µm. The `plate_steps` column counts all rigid contacts, so the pair of surfaces is unknown. The B probe sweep failed even though its nominal run was valid. The video shows the nominal stroke. The offset failure is in the [private report](ARTIFACTS.md#open-a-private-report).

### Side contact

The [rounded hook](models/tools/pads.xml) has two bearing surfaces 2 mm apart. Orange marks the tip, teal the heel. Both flank sweeps passed before the first lift. During the 150–180 ms preload, the four force columns show mean loads in mN. Positive radial force points inward. Negative vertical force pushes down.

| Video | Source | Tip | Heel | Radial | Vertical | Mesh | Step | Rotation |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-22cd8df30414.mp4) | [0af3ad4](https://github.com/xeroxandrew/o-ring/commit/0af3ad48d5a319682b39b1e63ce2832b9bc48ead) | 2.866 | 2.848 | 4.835 | -3.059 | 0.020% | 0.120% | 0.646% |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-b-d0eae1667327.mp4) | [dc77fd3](https://github.com/xeroxandrew/o-ring/commit/dc77fd376264b3e14115c41c9fbb6e4ad281eded) | 2.866 | 2.847 | 4.835 | -3.059 | 0.020% | 0.120% | 0.645% |

Each percentage is the largest change in those four forces. The [tests](PLAN.md#side-contact) compare 96 and 192 nodes, 50 and 25 µs timesteps and a half-edge rotation separately. Both pads stayed loaded. Peak overlap stayed below 0.76 µm, the frictionless controls had zero tangential load and the clearance passes never touched the ring. Neither plate saw an unintended strike.

The first build stopped in CTest. The single-contact path skipped initialization. After fixing it, [the heel carried the entire load](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-16a194b96b4d.mp4) on the reference mesh at [f713b21](https://github.com/xeroxandrew/o-ring/commit/f713b217b2cfdd79b292871a3851c546671fcc41). A vertical wrist hit a motion limit. At 79° pitch, [wrist roll and velocity feedforward](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-0a929e7c8b18.mp4) at [0b3bd74](https://github.com/xeroxandrew/o-ring/commit/0b3bd7404ab1970d154cb2a47b6e7e794b45f029) loaded both pads, but the combined 5.29 mN missed the 5.4 mN minimum. Increasing the response to total force error brought both plates to 5.71 mN against a 6 mN request.

The 61° approach tests a vertical retreat from a loaded outer flank. This hook cannot close around the ring, and the fixed-radius rod cannot flatten locally. The test leaves undercut engagement and a closing finger open. Next, identify the colliding surfaces on B and compare the same vertical stroke with an inward roll under bounded radial load. Plate C stays held out.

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
