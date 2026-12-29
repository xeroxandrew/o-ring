<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can one YAM arm lift a recessed O-ring and hold it long enough for a second arm to grip it? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 lift trial](src/simulation/extraction.cpp). It drives a [mounted tool](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the [tip and heel forces](src/physics/extraction.h) separately and [renders four views](src/rendering/contact.h). Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

[A · passive hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-1cd0403e41e7.mp4) · [B · passive hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-dce198f09b21.mp4) · [A · inward roll (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-8c0e01d1f525.mp4) · [B · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/probe-b-45a1a50030e5.mp4)

A [passive opposing finger](models/tools/clip.xml) held the ring on both plates for 100 ms in simulation. The original hook still slipped after rolling inward. A steeper probe cleared the rim on B. We stopped before second-arm capture. [Measurements and recordings](STATUS.md#loaded-rise).

## Run the station

Follow the [side contact and lift instructions](docs/cloud.md#side-contact-and-lift) to reproduce the full comparison. For the earlier press and slide test, use a draft release and run the following command.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
