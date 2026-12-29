# Results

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
