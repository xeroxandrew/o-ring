# Project status

## Phase 1 · Remote reference verified on 2026-12-29

From Windows, a Modal CPU worker built the C++20 executable with CMake and MuJoCo 4.2.0. Both CTests passed. They check deterministic replay, impact timing, recorded states, intentional removal of floor contact and the required command-line argument. The Python suite passed 22 tests covering reporting, artifact validation, publication rules and launch limits.

The reference drops a 10 g sphere of radius 10 mm through 50 mm under gravity at 9.81 m/s². It uses semi-implicit Euler integration with a 100 µs timestep. The 0.5 s trace contains 5,001 samples including the initial state.

| Measurement | Observed | Reference check |
|---|---:|---|
| First contact | 101.000 ms | Analytical impact 100.964 ms, within one timestep |
| Peak free-fall height error | 49.491 µm | At most 50 µm |
| Peak floor penetration | 179.455 µm | At most 500 µm for this fixture |
| Final center height | 9.999877 mm | Within 10 µm of 10 mm |
| Final vertical speed magnitude | Below 0.001 mm/s | At most 0.1 mm/s |

### What failed and what changed

The first run completed the physical test and report but failed during bundle verification on the mounted volume. The exact filesystem cause was not isolated. The revised worker verifies on native temporary storage, copies the private manifest last and commits the volume. The launcher independently reads and verifies every saved member. The two trajectories matched byte for byte.

The verified private bundle is `art_5aa23e8741abbd6d637fb20fa5ff5c1a` at source revision [50e51bf](https://github.com/xeroxandrew/o-ring/commit/50e51bf078a02d248680975e7846da1634e49ed3). See [retrieval instructions](ARTIFACTS.md). The HTML file was retrieved and checked for local replay data, control references and absence of external resources. Visual rendering in a desktop browser remains unverified.

### Next decision

Proceed to isolated YAM actuator and contact calibration. The rigid sphere's transient penetration is about six times plate C's nominal exposed height. Different shapes, loads and material models will give different errors. Establish tolerances specifically for ring contact and verify convergence on A and B. Keep C held out.

No dual-arm extraction, rubber validation, AI inference, training or hardware tests have been performed. Earlier hook-lift figures in [the plan](PLAN.md) are external background.
