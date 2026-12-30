<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can two YAM arms remove a recessed O-ring? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 simulation](src/simulation/capture.cpp). It drives [both arms](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the [four pad forces](src/physics/extraction.h) separately and [renders four views](src/rendering/contact.h). Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

Both arms peeled the ring from plates A and B and held it above the tray for 100 ms in simulation. The first grip let the ring touch the right carriage during travel. Increasing pad damping prevented that contact on the same path. [Measurements and limits](STATUS.md#tray-transfer).

[A · transfer](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-dbde34627068.mp4) · [B · transfer](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-52e9d58eb6fd.mp4) · [A · carriage contact](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-b6c7146571c5.mp4) · [B · carriage contact](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-4d7b4a1f7c7d.mp4) · [All recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-tray)

## Run the station

Follow the [transfer instructions](docs/cloud.md#tray-transfer) to reproduce the full comparison. For the earlier press and slide test, use a draft release and run the following command.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
