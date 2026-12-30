# Data sources for the YAM experiments

**Use recorded YAM motion to check the interface.** Keep the checkpoint fixed. Measure the consequences of its actions in closed-loop simulation. No public source here establishes that the robot can remove a recessed industrial seal.

## YAM recordings

| Source | Available signal | Decision |
|---|---|---|
| [AllenAI block session 13](https://huggingface.co/datasets/allenai/19012026-block-13) | Three 360 × 640 views, 14 state and action channels at 30 Hz, LeRobot v3 | **Phase 4 calibration only.** Compare the initial observation and moving windows with a hold baseline. Robocurve used this session for model selection. Keep the entire session out of training and independent evaluation. |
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
