<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can one YAM arm lift a recessed O-ring and hold it long enough for a second arm to grip it? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 contact test](src/simulation/contact.cpp). It drives a [mounted tool](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the load and [renders four views](src/rendering/contact.h). The [free-space test](src/simulation/station.cpp) checks both arms. Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

[A · hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/hook-a-7c748ff942de.mp4) · [B · hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/hook-b-a7a507e2aa5f.mp4) · [A · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-a-6593662d78ba.mp4) · [B · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-879fc6c73d3b.mp4)

Doubling the ring mesh changed the measured forces and diameter by at most 0.45% across both tools and both plates. The stroke tests pressing, sliding and withdrawal. Retention is still untested. [Measurements and limits](STATUS.md#mesh-convergence).

## Run the station

With [Modal and a draft release](docs/cloud.md) set up, use the draft tag for the recording.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
