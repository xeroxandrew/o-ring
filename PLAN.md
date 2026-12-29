# Industrial O-ring removal with two YAM arms

**Research plan · simulation only**

Can a robot remove a recessed seal, put it in a tray and correctly identify an empty groove? How much does task-specific training improve that result over scripted control and an existing bimanual policy?

This is a plan for experiments. [STATUS.md](STATUS.md) distinguishes measured results from proposals, and [ROADMAP.md](ROADMAP.md) records the decisions needed to advance. No hardware control is in scope.

## 1. Commercial hypothesis

Start with disassembled components held in a repeatable fixture at a high-volume remanufacturing facility. Possible later applications include hydraulic cylinders, pumps, fittings, valves and other industrial assemblies. A useful workstation would save technician time while keeping intervention, rework and damage rates low. Measure the manual workflow, cycle time, throughput, tooling life and component replacement risk before projecting a return on investment.

[Generalist's GEN-1.5 demonstration](https://www.youtube.com/watch?v=7OwU19Bs0Zw) shows installation and removal on a hydraulic rod gland. The open question is how well a system handles recessed, worn, oil-covered, brittle, deformed or adhered seals. A repeatable extraction method, specialized tools, corrective demonstrations and reliable inspection could differentiate this project. A simulated flat plate is only the first test case. Success here cannot establish real-world reliability, damage prevention or commercial viability.

## 2. Workstation and extraction mechanics

```text
                         overhead RGB
                              |
           left YAM           v            right YAM
           wrist RGB                       wrist RGB
               |                               |
           extraction hook               capture gripper
                      \                    /
                       [ ring in fixture ]     [ tray ]
              ============================================
                               work surface
```

1. Position both arms and locate the groove. Choose an approach that leaves room for the second arm.
2. Engage a small section of rubber. A wedge or gentle compression may be needed to create clearance.
3. Lift, pause and measure slip. A transient rise can disappear as soon as the tool moves.
4. Capture the raised loop with the second gripper, then transfer tension gradually.
5. Peel the remaining circumference out, lift clear, transfer to the tray and release.
6. Withdraw the tools and inspect the groove. If uncertain, reobserve, retry within limits or flag for human review.

Compare a straight probe, bent hook, rounded retaining hook, small closing finger, compression wedge and coordinated pinch. Vary tip radius, curvature, angle, insertion depth, offset, speed, hold time, capture direction and closing force. Check whether peeling lowers peak force and whether the second arm actually increases successful deposits.

## 3. Fixture geometry

The plate measures 60 × 46 × 8 mm. The annular groove has a 24.50 mm inner diameter and 32.50 mm outer diameter, giving 4.00 mm of radial width. The ring's inner diameter is 24.99 mm with a 3.53 mm circular cross-section. Its centerline radius is (24.99 + 3.53) / 2 = 14.26 mm. Convert millimeters to meters by dividing by 1,000. Use SI units internally, including radians for angles.

| Plate | Depth | Nominal exposed height | Role |
|---|---:|---:|---|
| A | 2.70 mm | 0.83 mm | Initial development |
| B | 3.20 mm | 0.33 mm | Advanced development |
| C | 3.50 mm | 0.03 mm | Sealed evaluation after numerical validation |

Exposure is cross-section diameter minus depth before deformation. The centered, unstressed ring has just 0.245 mm of radial clearance inside and 0.225 mm outside at its widest section. Generate the plate, groove and tool collision surfaces parametrically. Check the clearance against the actual collision representation. One convex hull can fill a recess. Test for unintended catches at seams.

## 4. Representing the robot

[MuJoCo Menagerie's YAM models](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/i2rt_yam/README.md) use MJCF, an XML description of linked bodies, shapes, joint limits, inertia and actuators. Compare the standard linear 3507 with the linear 4310 variant that includes a D405 wrist camera. Preserve [MIT notices](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/i2rt_yam/LICENSE) and pin the source revision. Check gripper travel, collision geometry, gains and camera calibration against the checkpoint's training setup before selecting a variant.

Each arm has six rotary joints and one gripper command. Two coupled finger positions must be mapped into one calibrated opening. Resolve joints by name. Use position and velocity limits, measure actual tracking and check collisions with the table, fixture and other arm. Inverse kinematics translates a desired tool pose into joint angles. Plan smooth, coordinated paths and measure tool motion under load, including deflection from the target.

## 5. Modeling the seal

MuJoCo integrates motion in small steps using gravity, actuator forces, elasticity, constraints and frictional contacts. Begin with a closed 1D flex, a ring of connected segments with finite collision radius. Set its circular shape as the resting shape. The [rod specification](https://mujoco.readthedocs.io/en/stable/XMLreference.html#flex-elasticity) supports bending and torsion. Axial stretch needs a separate edge model. Test stiffness and integration together. The YAM model's default `implicitfast` integrator is incompatible with this rod elasticity.

| Starting assumption | Value |
|---|---:|
| Material | Nitrile rubber |
| Nodes | 48 |
| Mass | 0.001 kg |
| Young's modulus | 3,000,000 Pa |
| Elastic damping | 0.0002 s |
| Ring–plate friction | 0.45 |
| Ring–tool friction | 0.70 |
| Timestep | 0.0001 s |

These are hypotheses. Confirm effective pairwise friction, contact compliance and recovery. A fixed-radius rod cannot resolve local rubber flattening under a hook. Adhesion, permanent set, aging, tearing and fragments require separate evidence and potentially a higher-fidelity model. Document limitations and recommend alternatives before changing the stack. Never attach the ring to a tool through a hidden constraint, pin, teleport or weld.

### Numerical credibility

- Test settling, stretch and recovery, local lift, sliding, compression, self-contact, retention and energy behavior independently. Record solver warnings, resets, penetration, contact forces or defined proxies and uncommanded motion.
- Compare 48, 96 and 192 nodes independently of 100, 50 and 25 microsecond timesteps. Rotate the discretization relative to the tool. Test geometry resolution and contact settings separately.
- At 48 segments, the maximum radial chord deviation is roughly 0.0305 mm. This is similar in magnitude to C's nominal exposure, although the axes differ. Segment length is roughly 1.87 mm, shorter than the 3.53 mm diameter. Check for artificial self-contact at rest before increasing resolution.
- Set error limits on A and B before evaluation. Reject unstable trajectories and penetration-assisted capture. Require stable tool rankings, slip, force and retained-lift measurements under refinement. Convergence establishes numerical consistency. Material accuracy ultimately needs physical measurements.

## 6. Scripted baselines

First use exact simulator geometry to isolate mechanical feasibility. Then repeat with ordinary camera and joint observations to isolate perception error. Track engagement, temporary lift, sustained retention over a predefined hold, partial extraction, complete extraction, controlled deposit and unsuccessful attempts. Record unintended plate contact and numerical invalidity separately even if the ring reaches the tray.

Earlier single-arm observations supplied for planning reported approximately 1.52 mm lift on A and 2.01 mm on B with a hook, less than 0.01 mm with a straight probe, loss of retention and plate contact after 0.05 mm inward error. These are unverified historical observations from another setup. Do not tune the simulator to reproduce them. Prioritize retention and clearance before training.

## 7. Model-independent architecture

```mermaid
flowchart TD
    Desktop["Windows · PowerShell · Git · results"] -->|reviewed code| GitHub["Public GitHub"]
    Desktop -->|approved job| Worker
    subgraph Worker["Modal worker"]
        World["C++20 · MuJoCo · two YAM arms and ring"]
        Control["C++ controls, collision checks and timing"]
        Policy["Script, mock, replay or OpenPI / JAX policy"]
        Eval["C++ evaluator and Python reporting"]
        World -->|RGB and joints| Policy
        Policy -->|target chunk| Control
        Control -->|bounded commands| World
        World -->|privileged truth| Eval
    end
    Eval --> Store["Private Modal Volume"]
    Store <-->|selected revisions| Hub["Hugging Face Hub"]
    Hub -->|pinned weights| Policy
    Store -->|small results and approved previews| Desktop
    Desktop -->|reviewed public metadata| GitHub
```

C++ owns simulation, physics, motion planning, IK, control, rendering, inference communication and scoring. Python manages Modal, OpenPI, dataset conversion, training and reports. CMake and CTest build and verify the native program remotely. Run conventional physics on CPU, use GPU acceleration when needed for inference or training, and keep the policy and simulator in the same container where practical. No per-timestep network calls.

## 8. What π0.5 sees and commands

A vision-language-action policy receives a task instruction, images and robot state, then predicts upcoming movements. [Robocurve's YAM checkpoint](https://huggingface.co/robocurve/pi0.5-yam) adapts Physical Intelligence's [OpenPI](https://github.com/Physical-Intelligence/openpi) to bimanual YAM tasks including blocks, packing and cables. Its published evaluation measured action prediction on recorded trajectories. Closed-loop extraction remains untested. Check Gemma terms and dataset provenance before redistribution or commercialization.

| Interface | Published convention to test |
|---|---|
| Observation | Text plus overhead, left wrist and right wrist RGB, 640 × 360 source |
| State | Left six joints and gripper, then right six and gripper |
| Units | Radians and calibrated grippers from 0 closed to 1 open |
| Output | 16 × 14 absolute position targets at 30 Hz |
| Loading | JAX / Orbax with checkpoint normalization statistics |

Compare the [public adapter](https://github.com/robocurve/inspect-robots/blob/main/examples/pi05/serve_pi05_yam.py) and [YAM conventions](https://github.com/robocurve/inspect-robots-yam#joint-space-vectors) to the selected simulation. Verify camera order, projection, channel order, orientation, timing, normalization, gripper polarity and joint offsets. Start with mock inference, replay, reaching, simple blocks and bimanual coordination. Evaluate the untouched checkpoint on A and B before adaptation.

At 30 Hz one chunk covers about 0.53 s. Test shorter execution windows with fresh observations. Accumulate time accurately across physics steps. The [pinned OpenPI transform](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/src/openpi/training/config.py#L115-L127) resizes images to 224 × 224. Over a 100 mm field, a 0.05 mm shift spans about 0.11 horizontal pixels. Test observability with controlled offsets. Compare direct AI control with a separate hybrid where AI selects an approach and a precision controller executes contact.

## 9. One episode, from launch to review

1. Check versions, launch constraints and approval. Start an ephemeral worker and load only required assets.
2. Reset the scene with a recorded seed. Let the ring settle and reject invalid initial contacts.
3. Capture synchronized views and joints. Issue an instruction such as “Remove the ring and place it in the tray.”
4. Get a target sequence and validate limits. Advance physics under actuator control. A 20 s episode at 100 microseconds per step requires 200,000 steps.
5. Reobserve as the hook approaches, lifts and tests retention. Record requested and executed actions. A slip can trigger a bounded retry or intervention.
6. Attempt capture, peeling, transfer and release. Compare visual inspection against independent simulator truth.
7. Save the trace, classify the outcome, verify artifacts, generate the report, close the worker and reconcile resource consumption. Review sanitized metadata before publishing.

## 10. Demonstrations and post-training

Collect scripted successes, simulated teleoperation, reviewed policy trajectories, corrections and recoveries. Preserve failed attempts for diagnosis and deliberate recovery training. Exclude unsuccessful actions from positive imitation labels unless specifically justified.

Record camera frames, joint positions and velocities, gripper state, commanded and executed actions, tool pose, contacts, force estimates, deformation, outcomes, timestamps, seeds and full configuration. Keep evaluator-only geometry and labels separate from policy inputs. Randomize groove and ring geometry, material properties, friction, positioning errors, lighting, cameras, tools and robot placement within documented ranges.

Pin a LeRobot schema. The checkpoint card describes v3 data while the [referenced OpenPI dependencies](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/pyproject.toml#L67) reference [LeRobot v2.1](https://github.com/huggingface/lerobot/blob/0cf864870cf29f4738d3ade893e6fd13fbd7cdb5/lerobot/common/datasets/lerobot_dataset.py#L72). Round-trip one episode through the actual loader before scaling. Check frame alignment and action timing. Keep all proprietary data private.

Verify that low-rank adaptation (LoRA), which trains a small set of additional parameters, supports this specific checkpoint. Require a load, training step, save, reload and inference test. The original training recipe is described as private. Use nested training sets of 10, 25, 50 and 100 demonstrations only when earlier results justify further work. Compare recovery demonstrations separately.

## 11. Evaluation and reporting

Freeze splits by scenario family and seed before training. Keep related trajectories, corrections and near duplicates together. Compare scripted, pretrained, adapted, recovery-trained and hybrid controllers on identical held-out conditions. Keep the privileged engineering controller clearly marked. Report sample counts, uncertainty, invalid runs and reasons for exclusions. Open plate C only after the physics and evaluation protocol are frozen.

Score extraction, controlled deposit, sustained retention, interventions, recoveries, false clears, time, peak contact forces, unintended contact, inference latency, resource use per success and generalization. A false clear requires a separate inspection decision and ground truth that residual material exists. A contact force alone cannot certify surface damage.

Generate private HTML reports with synchronized overhead, wrist and close-up replay, slow motion, trajectories, deformation, forces, outcomes, controller comparisons and resource tracking. Keep dense recordings in cloud storage. Render selected replays from compact traces where possible. Publish only reviewed, sanitized summaries.

## 12. Delivery, storage and risks

The desktop holds source, configuration, launch scripts and small requested results. GitHub holds public source, methodology, version history and an opaque [artifact index](ARTIFACTS.md). Private Modal Volumes hold working assets, traces, caches and inventories. Transfer selected datasets and checkpoints directly to verified private Hugging Face repositories within available allowances. Keep all financial plans and operational identifiers private.

The [six-phase roadmap](ROADMAP.md) starts with a remote reference test, then dual arms and ring validation, scripted extraction, untouched π0.5, proprietary data and controlled post-training. Stop at the first unresolved dependency. A failed mechanical test calls for tool or physics work. Inconsistent observations call for calibration. Weak learned behavior after a valid baseline motivates training. Each milestone should record changes, tests, failures, lessons, visual evidence, commit and artifact references, storage, private resource reconciliation and the recommended next step.
