<h1 align="center">o-ring</h1>

<p align="center">
  <a href="PLAN.md">Experiment</a> · <a href="STATUS.md">Results</a> · <a href="docs/cloud.md">Run on Modal</a> · <a href="ARTIFACTS.md">Replays</a> · <a href="CONTRIBUTING.md">Contribute</a>
</p>

Can two YAM arms remove a recessed O-ring? This repo compares a scripted controller with π0.5 in MuJoCo.

Start with the [C++20 simulation](src/simulation/capture.cpp). It drives [both arms](src/robotics/contact.h) against a [closed elastic ring](src/physics/fixture.cpp), measures the [four pad forces](src/physics/extraction.h) separately and [renders four views](src/rendering/contact.h). Python assembles the XML, launches the build on Modal and writes the report.

![Cross sections of the two development grooves, drawn to scale](docs/groove.svg)

Both grooves are 4 mm wide. Cut the second groove half a millimeter deeper and the hook has 60% less rubber above the surface.

In simulation, both arms peeled the ring from plates A and B, lowered it into the tray and withdrew. The groove stayed clear for the final 100 ms in all 36 distinct deposit cases. [Results and failed attempts](STATUS.md#tray-release).

[A · full sequence](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-5ce196383f35.mp4) · [B · full sequence](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-c3c09ba87a1a.mp4) · [All release attempts](https://github.com/xeroxandrew/o-ring/releases/tag/station-deposit)

The [pretrained YAM baseline](STATUS.md#pretrained-yam) missed all three stock tasks. The [scripted control](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-97081100ad19.mp4) passed all three. With [finer steps at first contact](STATUS.md#first-contact-and-camera-calibration), all eight π0.5 trials stayed below the overlap limit. None engaged the ring.

[Block tasks](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-b4c5b7e76db3.mp4) · [Refined π0.5 on A](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-a-7dc0a7ece5de.mp4) · [Refined π0.5 on B](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-b-c6345179f767.mp4) · [All calibration videos](https://github.com/xeroxandrew/o-ring/releases/tag/station-calibration) · [Data and training options](docs/data.md)

The [30 Hz controller](STATUS.md#guarded-command-replay) replayed all eight scripted deposits on A and B and rejected four incomplete deposits. The tightest clearance was 0.968 µm. [Run the check](docs/cloud.md#guarded-command-replay) · [Watch the replays](https://github.com/xeroxandrew/o-ring/releases/tag/station-tracking)

The [clearance check](STATUS.md#outward-clearance) passed all 30 replays. The narrowest margin at the finest step was 0.984 µm. We then recorded [12 scripted demonstrations and eight held-out runs](STATUS.md#demonstration-pilot) on A and B. [Reproduce the split](docs/cloud.md#demonstration-pilot) · [Watch the attempts](https://github.com/xeroxandrew/o-ring/releases/tag/station-pilot)

After [48 additional LoRA updates](STATUS.md#approach-training), mean joint error fell 26% over the first four predicted commands on the training demonstrations. On the four held-out starts, pretrained π0.5 and both adapters scored 0/4. The continued adapter hit the rim on both B starts before it could replan. [Watch A and B side by side with the pretrained policy](https://github.com/xeroxandrew/o-ring/releases/tag/station-approach)

The [command swaps](STATUS.md#clip-slide-isolation) traced the A1 stop to the left outer slide. It reached its limit with all four combinations of clip commands when the continued adapter drove the arms. On B, switching the right clip to its earlier commands replaced both rim strikes with plate-clearance stops. [Watch the four slides](https://github.com/xeroxandrew/o-ring/releases/tag/station-slides)

Compared with the [successful scripted paths](STATUS.md#arm-trajectories), the right tool drifted farther after continued training on all four starts. Over the first 10 ms its RMS distance rose from 28 to 38 µm. [Watch both arms against the script](https://github.com/xeroxandrew/o-ring/releases/tag/station-paths)

We [swapped the first three arm targets](STATUS.md#arm-target-preview) one at a time and in combination. Only scripting the first two cleared the first 33 ms on all four starts with both adapters. The model could still drive both grippers. [Watch the eight combinations](https://github.com/xeroxandrew/o-ring/releases/tag/station-preview)

When [π0.5 took over after two scripted arm targets](STATUS.md#two-target-arm-handoff), one of eight handoffs finished the 533 ms check. Its right tool ended 101 mm from the script. Three handoffs exceeded the simulator’s overlap limit. [Watch the controls, handoffs and finer retry](https://github.com/xeroxandrew/o-ring/releases/tag/station-armhandoff)

[Replaying the same three predictions](STATUS.md#handoff-contact-refinement) with smaller steps left one floor overlap on A1. A2 reached the first replan. B1 lost left clearance. The outcomes held across three ring meshes. Peak forces still varied. [Watch the contact traces](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-contact)

[Stiffening the floor under load](STATUS.md#handoff-impulse-and-floor-response) kept all 24 replays below the overlap limit. A1 then reached the left inner slide limit. A2 reached the first replan and B1 ran out of clearance. [Watch the impulse comparisons](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-impulse)

[Limiting both arms at handoff](STATUS.md#handoff-guards) brought all 24 replays to the first replan. None engaged the ring in those four commands. [Watch the command swaps and mesh checks](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-guards)

With [fresh predictions](STATUS.md#live-bounded-replans), all three bounded handoffs replanned twice. A1 briefly engaged the ring. All three stopped on plate clearance before the third replan. [Watch A](https://github.com/xeroxandrew/o-ring/releases/download/station-bounded-replans/hook-a-5aca65bd141d.mp4) · [Watch B](https://github.com/xeroxandrew/o-ring/releases/download/station-bounded-replans/hook-b-b5a19f6f7ee5.mp4)

[Constraining the approach and closing the clips at depth](STATUS.md#replan-clearance) kept both arms clear through three replans. All four pads stayed loaded for at least the last 150 ms on each start. Repeating the first prediction also worked on all three. [Watch A](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-764e6b543163.mp4) · [Watch B](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-167c3ba53b87.mp4) · [All controls](https://github.com/xeroxandrew/o-ring/releases/tag/station-replan-clearance)

[A fixed-speed controller](STATUS.md#fixed-speed-approach) seated both tools without model input on the same three starts. It still used the first two scripted arm targets for each placement. At the middle rate, the final four-pad contact interval was within 3.3 ms of live π0.5 on every start. [Watch A1](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-a-ed26ce064f5b.mp4) · [Watch A2](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-a-bf5156882a14.mp4) · [Watch B1](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-b-2f82c602407a.mp4)

[Swapping arms and clips separately](STATUS.md#arm-and-clip-contributions) showed where fresh predictions helped on A1. The arm targets gained 15.8 ms of contact over repeating the first reply and just 0.1 ms over fixed speed. [Starting from measured joints](STATUS.md#starting-without-the-scripted-pair) also seated both tools on all three calibrated starts without validation targets. [Watch all three](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-ab-55cea9c8b177.mp4) · [All comparisons](https://github.com/xeroxandrew/o-ring/releases/tag/station-arm-clip-contributions)

All eight [seating strategies](STATUS.md#lift-after-seating) retained the ring on A1, A2 and B1 through the same 1.50 mm picker lift. Every hold lasted 133 ms. Worst slip was 5.42 µm. On these calibrated starts, the fixed controller matched the retention result with no model input. [Watch the six comparisons](https://github.com/xeroxandrew/o-ring/releases/tag/station-seating-retention)

With [the plate shifted under fixed arm starts](STATUS.md#matched-plate-offsets), fixed speed retained the ring in 9/9 trials and live π0.5 in 8/9. At +25 µm on B1, the live picker ran out of shaft clearance before lift. Fixed speed kept 6.47 µm. [Watch B1](https://github.com/xeroxandrew/o-ring/releases/download/station-plate-offsets/hook-b-7c8be324b883.mp4) · [All three starts](https://github.com/xeroxandrew/o-ring/releases/tag/station-plate-offsets)

[Changing only the left clip schedule](STATUS.md#picker-clearance-on-b1) restored 9/9 with live feedback. The B1 stop tracked the clip commands at both timesteps. Changing the first arm speed alone still triggered the guard. [Watch the clip swaps](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-726ebe79d666.mp4) · [Corrected B1](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-eb5003960f79.mp4) · [All seven recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-offset-clearance)

At −25 µm the [fixed right clip](STATUS.md#receiver-clip) recovered about 10 µm of clearance on A2 and B1 and 1.1 µm on A1. The result held on both fixed and recorded arm commands. All 12 lifts retained the ring. [Watch B1](https://github.com/xeroxandrew/o-ring/releases/download/station-receiver-clip/hook-b-7321e98a8c14.mp4) · [All three starts](https://github.com/xeroxandrew/o-ring/releases/tag/station-receiver-clip)

With [both clips fixed](STATUS.md#live-arms-with-fixed-clips), fixed speed and live π0.5 each retained the ring in all nine trials. Shifting the plate changed the bounded arm targets in only one of six shifted cases. [Watch B1 at all three offsets](https://github.com/xeroxandrew/o-ring/releases/download/station-live-arms/hook-b-5424294a70fe.mp4) · [All three starts](https://github.com/xeroxandrew/o-ring/releases/tag/station-live-arms)

[Aligning both tools from the wrist views](STATUS.md#lateral-alignment) raised worst clearance from 5.98 to 9.22 µm. Using the exact shift gave 9.47 µm. All nine wrist-guided lifts retained the ring, though two placements lost clearance. [Watch B1](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-b-6868b6391a79.mp4) · [All six comparisons](https://github.com/xeroxandrew/o-ring/releases/tag/station-lateral-alignment)

[Starting the correction at reset](STATUS.md#wrist-correction-timing) raised the minimum clearance to 25.68 µm. Both 67 ms schedules held the ring in 9/9 cases. The gradual start reduced the largest sampled overshoot from 2.09 to 0.91 µm. [Watch B1](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-b-c917842f11e9.mp4) · [All four schedules](https://github.com/xeroxandrew/o-ring/releases/tag/station-early-alignment)

## Run the station

Follow the [pretrained evaluation](docs/cloud.md#pretrained-policy) to check the cameras and controls, then run π0.5. See the [contact and camera checks](docs/cloud.md#contact-and-camera-checks) to reproduce the refinement. For [repeatable first predictions](STATUS.md#first-prediction-across-workers), use [the same compiler setting](docs/cloud.md#first-prediction-across-workers) on both runs.

Follow the [release instructions](docs/cloud.md#tray-release) to reproduce the full comparison. For the earlier press and slide test, use a draft release and run the following command.

```sh
python -m cloud.launch run contact --plate A --tool hook --video-draft station-example
```

The left arm presses, slides and withdraws. The worker repeats the stroke after a reset and checks friction, deformation and mesh sensitivity. Use `run station` in place of `run contact` for the [two-arm inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2).

[See the measurements](STATUS.md) or inspect the run index offline with `python -m cloud.artifacts list`.

For a small native build without robot meshes or rendering, [run the sphere drop](docs/cloud.md#native-build).
