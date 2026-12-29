# Results

## Loaded contact

**Hold off on extraction.** Doubling the node count changed the hook's mean hold force by 16.3% on both plates. The [limit](https://github.com/xeroxandrew/o-ring/issues/7) is 10%. On A the change was 6.29 to 5.41 mN. Halving the timestep from 50 to 25 µs changed the checked responses by at most 1.8% on A and 2.0% on B.

### Press and slide

The [controller](src/robotics/contact.h) requested 8 mN down and a 300 µm stroke. Each video shows the run at 96 nodes and a 50 µs timestep. Hold and slide are mean normal forces. Drag sums tangential force magnitudes at the contact patches, averaged over the slide. Overlap includes the floor. The [source revisions](ARTIFACTS.md) match the tested code byte for byte.

| Video | Source | Hold | Slide | Drag | Relative travel | Peak diameter change | Peak overlap |
|---|---|---:|---:|---:|---:|---:|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-a-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 6.29 mN | 8.33 mN | 4.07 mN | 272 µm | 11.33 µm | 0.77 µm |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-b-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 6.30 mN | 8.34 mN | 4.08 mN | 271 µm | 11.58 µm | 0.77 µm |
| [B · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/probe-b-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 4.36 mN | 8.32 mN | 3.59 mN | 283 µm | 8.29 µm | 0.93 µm |

The hook maintained contact through the 20 ms hold and 60 ms slide on both plates at the reference settings. Removing tool friction reduced drag to zero and increased relative travel to 300 µm. The clearance passes never touched the ring. Changing pitch to 50° still passed on both plates.

Seven of nine hook trials passed on A and six on B. The 48-node and half-segment rotation trials failed on both plates. B also failed at 100 µs. With the mesh rotated, peak diameter change rose by 14.0% on A and 9.7% on B. The [test](src/simulation/contact.cpp) combines continuity and withdrawal checks into one flag. Record the first missed contact and the last loaded timestep next.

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

The [current controller](src/robotics/contact.h) stops at the unloaded crown and ramps the load through the servos. On A, the hook's peak overlap fell to 0.77 µm and peak tracking error to 1.23 µm. These are simulated tracking errors with a rigid tool. They exclude shaft bending.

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
