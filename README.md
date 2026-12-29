<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can one YAM arm lift a recessed O-ring and hold it long enough for a second arm to grip it? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

## Run the reference

On Linux with [MuJoCo 4.2.0](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0) unpacked at `MUJOCO_ROOT`, CMake 3.20+, a C++20 compiler and Python 3.12:

```sh
cmake -S . -B build -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build
ctest --test-dir build --output-on-failure
build/oring_reference --output-dir runs/drop
python -m cloud.report runs/drop
```

Open `runs/drop/report.html`. A sphere falling 50 mm should hit the floor at 100.964 ms. The test also removes the floor and checks that the run fails. Use a fresh output directory to repeat it.

On Windows, [run the same test remotely](docs/cloud.md) without installing a compiler. [Inspect recorded runs](ARTIFACTS.md) with `python -m cloud.artifacts list`. Only the index is public.
