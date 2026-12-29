<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can one YAM arm lift a recessed O-ring and hold it long enough for a second arm to grip it? This repo tests the mechanics in MuJoCo before comparing scripted control with π0.5.

Start with the [C++20 simulation loop](src/simulation/station.cpp). It drives the [two arms](src/robotics/arms.h) and renders five views. The [ring test](src/physics/validation.cpp) runs separately. Python assembles the scene, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

[Plate A · hook (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-v2/art_444addc127443e92c38381c538c8f7bc.mp4) · [Plate B · probe (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-v2/art_c002febc441f5fab085a85001413f1a3.mp4)

## Run the station

With [Modal and a draft release](docs/cloud.md) set up, use the draft tag for the recording.

```sh
python -m cloud.launch run station --plate A --tool hook --video-draft station-example
```

The arms move above the plate, hold for half a second and repeat after a reset. The [replay](ARTIFACTS.md) shows the bench, overhead camera, both wrists and the groove. The tool stops short of the rubber. A separate test measures how far the ring moves under a known load.

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
