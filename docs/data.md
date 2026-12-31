# Data sources for the YAM experiments

**Use recorded YAM motion to check the interface.** Keep the checkpoint fixed. Measure the consequences of its actions in closed-loop simulation. No public source here establishes that the robot can remove a recessed industrial seal.

## YAM recordings

| Source | Available signal | Decision |
|---|---|---|
| [AllenAI block session 13](https://huggingface.co/datasets/allenai/19012026-block-13) | Three 360 × 640 views, 14 state and action channels at 30 Hz, LeRobot v3 | **Phase 4 calibration only.** Compare the initial observation and moving windows with a hold baseline. Robocurve used this session for model selection. Keep the entire session out of training and independent evaluation. |
| [TeleArms YAM cube v4](https://huggingface.co/datasets/mliu48/telearms-yam-cube-v4/tree/fa8f65ed59132b1ceb1ce9320ac9db1d38bb45e2) | Recorded bimanual control of a simulated cube | **Interface check only.** [Check](../cloud/teleop.py) the first Parquet shard for 30 Hz alignment, arm order and finite 14-channel states and actions. Exclude boundary episodes and all video. |
| [MolmoAct2 Bimanual YAM](https://huggingface.co/datasets/allenai/MolmoAct2-BimanualYAM-Dataset) | Bimanual demonstrations with top and wrist cameras | Check data conventions against the [checkpoint card](https://huggingface.co/robocurve/pi0.5-yam). Its original training sessions cannot establish independent generalization. Resolve overlap at the original session level before considering any reuse. |
| [XDOF ABC-130k](https://huggingface.co/datasets/XDOF/ABC-130k) | YAM teleoperation in MCAP with calibration, joint commands and optional subtask annotations | **First external training candidate.** Select a small set of coordinated grasps, handoffs and precise placements. Verify time alignment, base frames and hand calibration before mapping actions. |
| [NVIDIA YAM FailureGen](https://huggingface.co/datasets/nvidia/yam-bimanual-failuregen-unannotated) | 80 real reel transfers with three views and 14-channel telemetry at 30 Hz | **First recovery candidate.** Review and label handoff, loss, recovery and bin placement. The source does not supply outcomes. Keep failed actions out of positive imitation targets. |

The AllenAI and XDOF cards list Apache 2.0. NVIDIA lists CC BY 4.0. Record the exact version, notices and any additional upstream conditions before use. A dataset license and a model license apply to different artifacts.

Select the first two non-overlapping cycles in the first minute of episode 0 using measured joints before inference. Each cycle needs 10 mm of descent, a drop of at least 0.15 in normalized aperture and 10 mm of rise with the hand still closing or closed. Height comes from [C++ forward kinematics](../src/simulation/policy.cpp). A rising wrist alone does not prove a grasp. Search the remainder of the session separately for a right-hand cycle. If none qualifies, use the first right-hand window with at least 0.05 rad of joint motion or 0.10 of aperture change.

Require all three image timestamps within 5 ms. Compare each 16-step prediction with the recorded targets starting at the observation row. Score final target direction on channels moving by at least 0.02 rad or 0.05 aperture units. Estimate delay per channel by correlating three-frame changes in command and state at offsets from −6 to +6 frames. Report the strongest absolute correlation with its sign. Quiet channels give unreliable delays. See the [moving-window results](../STATUS.md#moving-yam-observations).

## Contact and deformable objects

These sources inform experiments, perception and failure labels. The arm geometry, material or task differs from the station.

| Source | What to take from it | Boundary |
|---|---|---|
| [TU Wien REASSEMBLE](https://researchdata.tuwien.ac.at/records/0ewrv-8cb44) | Industrial disassembly, segment success labels, force/torque and multiple views | Test contact and phase detectors. A measured wrist wrench differs from a simulated pad load. |
| [Copper ring insertion attempts](https://zenodo.org/records/6364950) and [validation](https://zenodo.org/records/6390496) | Pose, imagery and wrist forces for different insertion outcomes | Compare failure detection on rigid rings. Preserve the validation split. |
| [RH20T](https://rh20t.github.io/) | Robot motion, multi-view imagery, audio and force/torque | Explore contact timing and sensor fusion where permitted. Exclude absent sensors from deployed inputs. |
| [AURSAD](https://zenodo.org/records/4559556) | Screwdriving anomalies | Stress-test anomaly scoring on an unrelated industrial task. |
| [Berkeley gasket assembly](https://berkeleyautomation.github.io/robot-gasket/) | Narrow-channel perception and partial alignment criteria | Methods reference. The project describes teleoperation, but access to reusable trajectories is unconfirmed. |
| [Elastic ring assembly](https://zenodo.org/records/5900499) | Fixture design and elastic ring handling | Paper and demonstration reference only. An insertion cannot simply be played backwards as removal. |
| [HANDLOOM](https://proceedings.mlr.press/v229/viswanath23a.html) | Tracing a thin deformable object under occlusion | Perception reference. Open cable topology differs from a closed seal. |

## Wider search

| Source | Potential use | Main cost or limitation |
|---|---|---|
| [AIST bimanual manipulation](https://aistairc.github.io/aist_bimanip_site/) | Annotated leader-follower demonstrations for temporal segmentation | ALOHA joint frames and grippers |
| [ALOHA](https://tonyzhaozh.github.io/aloha/) and [Mobile ALOHA](https://mobile-aloha.github.io/) | Fine manipulation, coordination and co-training comparisons | Different arms, and mobile-base motion in some tasks |
| [RoboCOIN](https://flagopen.github.io/RoboCOIN/) | Search annotated subtasks for cooperative manipulation | Multiple platforms and recording conventions |
| [UMI](https://umi-gripper.github.io/) | Task-space demonstration collection with handheld tools | Requires tool calibration, timing checks and inverse kinematics |
| [DROID](https://droid-dataset.github.io/) | Visual diversity and approach behavior | Single Franka arm and different cameras |
| [BridgeData V2](https://rail-berkeley.github.io/bridgedata/) | Language and object appearance diversity | Different embodiment and task distribution |
| [Open X-Embodiment](https://robotics-transformer-x.github.io/) | Find component datasets with relevant manipulation skills | Trace source licenses and deduplicate against direct imports |
| [robomimic](https://robomimic.github.io/docs/datasets/overview.html) | Baseline loaders and comparisons of demonstration quality | Separate simulated and physical sources. Do not transfer simulator-only state into policy input. |

These are candidates for review. A project link alone does not grant permission to train or redistribute the recordings. Prioritize the YAM sources before investing in cross-robot retargeting.

## Private task data

1. Reproduce the A/B scripted checks. Log synchronized observations, commanded and applied targets and separate evaluator measurements. The clip controller can act between 30 Hz frames. Require a replay at the policy rate before treating any scripted trajectory as an executable demonstration.
2. Collect teleoperated corrections in simulation near the insertion limit, loss of grip, partial extraction, obstructed withdrawal and rejection of false clears. Keep recovery targets distinct from the failures that precede them.
3. Randomize lighting, viewpoint and placement first. Add changes to material or wear only where the physics has passed the corresponding checks. Keep plate C sealed.
4. Assign whole source sessions, scenes and related variants to splits before generating clips. Track revision, license, task, operator pseudonym, calibration, timestamp convention, checksums, exclusions and duplicate groups privately. Preserve held-out sessions across all model comparisons.
5. Start with an approved small sample. Verify a round trip through the pinned loader, test for mirrored images and swapped arms, and compare the first and last timestamp of every action chunk. Report both raw and bounded commands. Keep private datasets, model files and run traces out of Git.

### Scripted episodes

Each [collection run](cloud.md#scripted-collection) records a 4.7 s script on one plate. The [collector](../src/simulation/collection.h) samples three RGB cameras and both arms immediately before issuing a command. The 141 intervals include a final measured state at 4.7 s. There is no action after that state.

| Private member | Interpretation |
|---|---|
| `lerobot/` | One [v2.1 episode](../cloud/episodes.py). Lossless 640 × 360 RGB in Parquet, joint state, absolute targets and one task instruction. Channels are left then right, each six angles in radians and one normalized aperture. The opposed clips use a 0.38 mm slide scale. |
| `native/transitions.csv` | Actual tick and time at both ends. State, velocity, IK target, servo input at the first physics step and measured next state. Aperture velocity is in inverse seconds. |
| `native/evaluator.csv` | Separate tool positions and quaternions (wxyz), pad loads and penetrations, support forces, strain, 96 ring vertices and groove occupancy. |
| `native/calibration.csv`, `native/scene.json`, `native/validation.csv` | Camera projections and axes, seed, optical settings, insertion errors and native deposit verdict. |
| `replay/` | The guarded controller's actual command prefix, bounded references, states, stop reason and contact diagnostics. |

The loader indexes observations on the exact 30 Hz grid. The native clock rounds each boundary independently to the nearest step, including the change from 25 to 6.25 µs at 4.4 s. The loader checks each of the 141 windows against the original RGB bytes, state, 16 commands and timestamps. The last 15 windows repeat the terminal action under a padding mask. Consume only unmasked targets.

The [C++ tracker](../src/robotics/policy.h) follows the approach with cubic interpolation. Once four consecutive samples agree on all 12 arm joints, it starts a quintic B-spline at rest. The spline uses two past and three future targets, repeating the endpoints where needed. Without that hold the arms stay on cubic interpolation. The clips use separate cubic commands. A full closed-to-open command starts a 0.4 ms ramp at the start of its interval.

The drive compensates joint inertia and friction with bounded feedback. It sees joint motion and the command sequence. It gets no placement label, script phase, contact score or future measured state. [The replay check](cloud.md#guarded-command-replay) uses the original placement at reset and keeps the refined first interval and camera guard. Only a complete, guarded deposit counts as executable. A closed clip or a tool left over the tray always counts as a negative control.

Seed zero keeps the reference optics. The other five seeds vary overhead position by at most 10 mm per axis and scale the two lights independently by up to 10%. Placement cases use a shallow error of 0 or 35 µm and radial offsets of 0 or ±50 µm. These paired changes exercise the recorder. They cannot isolate the effect of a single parameter. Both plates and all variants belong to one development group. The manifest marks this group ineligible for training across reruns.

### Demonstration pilot

The [placement plan](../cloud/pilot.py) assigns a pair of shallow and radial errors to a split before either plate runs. A and B have different groove depths. They stay together for each placement, with independent seeds for the overhead camera and lighting. The retry and its missed opening share a seed within each plate.

| Set | A/B pairs | Selection |
|---|---:|---|
| Train | 6 | Successful native deposit and 30 Hz replay |
| Validation | 2 | Same checks, reserved for model selection |
| Test | 2 | Same checks, reserved for the final comparison |
| Recovery | 1 | Paired open and held branches per plate, diagnostic only |
| Stress | 4 | Mixed physical changes, diagnostic only |

Keep every held-out placement in the closed-loop score, even if an attempt fails. Never build the evaluation list from successful windows. The [selector](../cloud/corpus.py) checks the protocol, group assignment and hashes of full RGB and command sequences. It rejects repeated eligible trajectories. The right arm repeats one sequence per plate across splits. Clip timing is identical. This tests new placements of the same task.

Use `cloud.corpus.from_index(pins, split)` on the mounted volume. Each item supplies three HWC RGB arrays in bytes, a camera mask, 14 measured joint and aperture values, a prompt and a 16 × 14 absolute target array. The last 15 padded windows stay out. Adjacent chunks share 15 actions. Report episodes and placement families alongside window counts. Keep evaluator measurements, seeds and split labels out of the model.

The [four stress cases](../src/physics/variation.h) vary ring centerline radius by ±4 µm, Young’s modulus by ±3% and sliding friction by ±0.02 around 0.45. The [compiled model](../src/physics/calibration.h) also moves each base by ±4 µm and each jaw by ±2 µm. Base motion tracks friction and jaw spacing tracks radius. These combinations cannot isolate a single cause or establish a manufacturing tolerance.

The [teleoperation check](../cloud/teleop.py) covered 98 cube episodes and 50,747 rows, counted once across both plates. Those commands never enter the O-ring splits. The two release corrections came from the script. Human demonstrations of seal extraction remain a separate collection task.

### Ten demonstrations

The [sampler](../cloud/ten.py) selects one full window from each of the first five training placements on each plate. For pairs 1 through 5 the start frames are 0, 16, 36, 78 and 125 respectively. This covers different parts of the script in one small batch. The last window ends at frame 140. Neither the sixth pair nor any validation, test, recovery, stress or public examples contribute gradients.

The [training worker](../cloud/adapt.py) uses the same YAM normalization, prompt, camera order and 16-step horizon as inference. It encodes the joint state in the prompt, pads the absolute targets from 14 to 32 channels and computes the pinned [π0.5 flow-matching loss](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/src/openpi/models/pi0.py). It disables image augmentation and reuses the same noise and flow times for both measurements.

Only the [action expert](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/src/openpi/models/gemma.py) gets LoRA factors. Rank and scaling parameter α are both 32. Initialize the first factor from a normal distribution with standard deviation 0.01 and the second at zero. Accumulate ten gradients at the same weights, take their mean and apply Adam once at 0.0001. Seed 6001 fixes the per-example draws. Compare the 14 decoded channels over all 16 actions at ten sampling steps. A change in loss on these same windows measures the update only.

### Approach windows

The [continuation](../cloud/approach.py) uses the same ten demonstrations. Each provides 12 overlapping windows starting at frames 0–11, before the script's first stationary span. Each target covers 16 commands, so the last window ends at frame 26. This gives 120 windows. The number of independent demonstrations stays at ten.

The worker reloads the one-step adapter and checks its original ten predictions. That checkpoint contains no optimizer state. Start Adam at 0.0001 with fresh moments and retain them through 48 updates. Each update averages ten gradients, one per demonstration. The [schedule](../cloud/ten.py) visits each window once per pass and mixes the start offsets across four passes. Seed 6101 supplies a fresh flow draw per example and step. The base model stays frozen.

Use seed 6102 to measure loss before and after training on identical draws. At frames 0, 4 and 8 compare decoded targets from the pretrained, one-step and continued policies to the same recorded commands. Report absolute errors for twelve joint angles and two normalized clip openings separately over the first command, the four commanded steps and all 16 targets. These observations come from the training demonstrations. Measure engagement separately with [live validation](cloud.md#approach-training).

## Which architecture to test

| Approach | Data needed | What could go wrong |
|---|---|---|
| Unchanged π0.5 | RGB, joint feedback and instruction | Distribution shift from the training rig. Establish this reference first. |
| Direct behavior cloning with adapters | Successful extractions and corrections | A low action error can hide failed contact. Check adapter support before choosing LoRA. |
| Mixed training | A fixed budget of task demonstrations plus compatible YAM examples | Extra data can overwhelm rare engagement events. Match update count and report task sampling weights. |
| Staged training | General handling first, then task-specific refinement | Forgetting and additional compute. Compare against direct adaptation at equal task exposure. |
| Learned skill selection with C++ control | Stage labels, target estimates and recovery choices | The precision controller needs a reliable target. Count any use of simulator truth as an oracle experiment. |
| Bounded residuals | Small corrections to a scripted path, aligned sensor histories and failures | A learned correction may exploit inaccurate contact physics. Test only with deployable observations. |

First compare direct adaptation with skill selection on the same held-out cases. Vary the presence of public examples separately for each. Compare 10, 25, 50 and 100 task demonstrations only as evidence warrants. Keep the scripted controller and the unmodified checkpoint fixed. Report stage completion, guard stops, invalid simulations, false clears, latency and recovery separately.
