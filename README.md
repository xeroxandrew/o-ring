<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can one YAM arm lift a recessed O-ring and hold it long enough for a second arm to grip it? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 lift trial](src/simulation/extraction.cpp). It drives a [mounted tool](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the [tip and heel forces](src/physics/extraction.h) separately and [renders four views](src/rendering/contact.h). Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

[A · hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-2777ab6833cb.mp4) · [B · hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-b-b2e1cbf004f6.mp4) · [A · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-a-d22eb6f4a219.mp4) · [B · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-b-ce7a2929fe36.mp4)

The rounded hook and straight probe both engaged the ring, then slipped as the arm rose. Neither held the ring on A or B. One outward probe trial on B triggered unintended contact. [Measurements and recordings](STATUS.md#scripted-lift-and-retention).

## Run the station

Follow the [side contact and lift instructions](docs/cloud.md#side-contact-and-lift) to reproduce the full comparison. For the earlier press and slide test, use a draft release and run the following command.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
