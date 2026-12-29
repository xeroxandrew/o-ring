<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can two YAM arms pass a recessed O-ring from one tool to the other? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 handoff](src/simulation/capture.cpp). It drives [both arms](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the [four pad forces](src/physics/extraction.h) separately and [renders four views](src/rendering/contact.h). Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

Both plates passed the 100 ms handoff at the 180 µm target and the 145 µm shallow boundary. The 50 µs step understated receiver slip by up to 10.50 µm. The frictionless control also exceeded the contact overlap limit. Both checks remain open before peeling. [Measurements and limits](STATUS.md#second-arm-capture).

[A · handoff (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-9743e0fb9ecf.mp4) · [B · handoff (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-1ad315f3a2c4.mp4) · [All capture recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-capture)

## Run the station

Follow the [capture instructions](docs/cloud.md#second-arm-capture) to reproduce the full comparison. For the earlier press and slide test, use a draft release and run the following command.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
