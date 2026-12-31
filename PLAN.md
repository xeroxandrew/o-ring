# Removing a recessed O-ring

Can one YAM lift enough rubber for a second YAM to grip it? If so, how often can the pair remove the whole seal, release it into a tray and correctly identify an empty groove? Compare scripted control with π0.5 before and after training on the task.

[Results](STATUS.md) · [Roadmap](ROADMAP.md) · [Run an experiment](docs/cloud.md)

## Why retention matters

A hook can raise the ring a millimeter and still lose it before the second arm arrives. In an earlier single-arm setup, a hook reportedly lifted 1.52 mm on A and 2.01 mm on B before slipping. A probe lifted less than 0.01 mm. Moving 0.05 mm inward caused plate contact. Treat these observations as hypotheses from another setup.

[Generalist demonstrated](https://www.youtube.com/watch?v=7OwU19Bs0Zw) removal and installation on a hydraulic rod gland. A remanufacturing shop also encounters compressed, oily, brittle and adhered seals. Start with a repeatable fixture for one family of disassembled parts. For cylinders, pumps, valves or fittings, compare manual and robotic cycle time, interventions, tooling life, rework and damage before drawing commercial conclusions. This study runs entirely in simulation.

## Fixture

The 60 × 46 × 8 mm plate has a 4 mm wide groove between diameters 24.50 and 32.50 mm. The ring has a 24.99 mm bore and a 3.53 mm circular cross-section. Its centerline radius is 14.26 mm. The centered ring leaves only 0.245 mm of radial clearance inside and 0.225 mm outside.

| Plate | Depth | Exposure before deformation | Use |
|---|---:|---:|---|
| A | 2.70 mm | 0.83 mm | Development |
| B | 3.20 mm | 0.33 mm | Development |
| C | 3.50 mm | 0.03 mm | Held out |

The [fixture generator](src/physics/fixture.cpp) uses meters (1 mm = 0.001 m). A cylinder, floor and convex rim sectors leave the groove open. Check for catches at sector boundaries.

## What the physics can tell us

The [fixture](src/physics/fixture.cpp) uses a free, closed [MuJoCo rod](https://mujoco.readthedocs.io/en/stable/XMLreference.html#flex-elasticity). The discrete integrator supports rod bending and torsion. Edge constraints approximate axial compliance. The radius stays fixed. We disable self-contact for the unfolded ring because nearby capsules overlap at rest.

Assume 1 g of nitrile, Young’s modulus 3 MPa, damping 0.0002 s and friction coefficients 0.45 against the plate and 0.70 against the tool. Measure slip and recovery before trusting these values. A fixed-radius rod misses local flattening. Adhesion, aging, permanent set and tearing need separate validation.

1. Test settling, sliding, stretch, compression, local lift and recovery separately. Record forces or clearly labeled proxies, penetration, unexpected motion, resets and solver warnings.
2. Vary 48, 96 and 192 nodes independently of 100, 50 and 25 µs timesteps. Rotate the loop relative to the hook. At 48 nodes the radial chord error is 30.5 µm. Segments are 1.87 mm long, shorter than the ring’s thickness. Check for artificial overlap before enabling self-contact for folded loops.
3. Set tolerances on A and B. Require consistent retained lift, slip, forces and tool rankings under refinement. Reject unstable or penetration-assisted captures. Never pin, weld or teleport the rubber. Keep C sealed until the physics and scoring rules are fixed.

### Press and slide

The [C++ driver](src/robotics/contact.h) starts the mounted tip 0.35 mm above the unloaded crown. At 45° pitch, the arm reaches the unloaded crown at 65 ms. The controller then requests 8 mN down through the joint targets, slides 0.30 mm along the groove and withdraws. The tip reference is the named site minus the cap radius in Z. The force request ramps up over 30 ms and ramps down from 200 to 220 ms. Only the actuators move the arms after reset. No forces are applied directly to the ring in this trial.

[Contact measurements](src/simulation/contact.cpp) sum normal forces and tangential force magnitudes over active tool patches. Hold is the mean normal force from 120 to 140 ms. Slide and drag cover 140 to 200 ms. Slip compares the change in tool Y position with that of the material point initially on the negative X axis, interpolating between vertices for a rotated mesh. It approximates relative travel during the stroke. The deflection column tracks changes in the distance between opposite material points. Penetration is the largest simulated contact overlap. These quantities measure different effects.

Each pair has four controls at 96 nodes and 50 µs. Leave 150 µm clearance, remove tool friction, increase pitch to 50° or rotate the loop by half a segment. Compare 48, 96 and 192 nodes at 50 µs and 100, 50 and 25 µs steps at 96 nodes. The [screen](https://github.com/xeroxandrew/o-ring/issues/7) requires contact throughout hold and slide, no plate strikes, clean withdrawal and less than 5 µm overlap. The [comparison](src/physics/review.cpp) checks normal forces, drag, peak diameter change and both squeeze loads against the finer result. Check contact metrics again against the unrotated loop. Every change must be below 10%. A zero denominator fails the comparison. A failed measurement stays in the report. Warnings, invalid states and replay mismatches stop the run.

### How the tip crosses a vertex

The collision surface is a chain of overlapping capsules. Two neighboring capsules can touch the same rounded probe. A 2 mm hook can span several. Giving each contact a full spring and damper makes the response depend on how many segments touch the tool.

Use [elliptic friction](https://mujoco.readthedocs.io/en/stable/modeling.html#solver-parameters) on the assembled station and on the isolated fixtures. The tool uses a nominal 4 kN/m patch stiffness, equivalent to 2 µm of elastic overlap at 8 mN. This is a numerical assumption. The ring mass, section, bending model, friction coefficients and requested load stay fixed.

For a localized load the mass per vertex halves each time the node count doubles. The [MuJoCo solver](https://github.com/google-deepmind/mujoco/blob/4.2.0/src/engine/engine_core_constraint.c#L2494-L2545) uses inverse mass to regularize contact. The [C++ test](src/simulation/contact.cpp) sets the tip impedance to `1 − m / (k τ²)` with node mass `m`, stiffness `k` and `τ` equal to the time constant times damping ratio. Floor contact is spread over the loop, so it keeps its original impedance.

Between collision detection and the constraint solve, scale each spring constant by `max(depth) / sum(depth)` over the working end. Allocate damping in proportion to depth, with a minimum relative depth of one part per million to avoid division by zero. The total nominal elastic force then depends on the deepest overlap, and the total nominal damping stays constant apart from the depth floor. Each contact retains its own normal, velocity and friction cone.

The [test](src/simulation/contact.cpp) rejects tool contact beyond one cap diameter from the probe tip or beyond 2 mm plus one cap diameter from the hook tip. It also requires an absolute vertical normal component of at least 0.9. Treating all contacts in that region as one patch assumes an unfolded ring pressed from above. The test cannot distinguish separate heel and tip loads. Revisit that assumption before applying the model to side contact or capture.

The report counts missed steps during hold and slide separately. It also records the last loaded step, residual contact after withdrawal and the number of changes in which element carried the most normal load. Each measured force comes from the solver.

### Independent loads

- [Floor friction](src/physics/friction.cpp) disables the side walls. A uniform horizontal load acts for 20 ms after settling. The change in momentum gives the opposing force, normalized by weight. A second 20 ms interval checks deceleration after release.
- [Ring deformation](src/physics/squeeze.cpp) applies opposed forces over two 60° arcs. Measure the change in diameter under 4 and 12 mN per side with the groove intact, then the residual 10 ms after release. The rod has a fixed cross-section. A smaller diameter here means the loop changed shape. It cannot measure local rubber flattening.
- [Sector seams](src/physics/seams.cpp) use ray casts across the compiled rim meshes at a 17 mm radius. This catches gaps and height errors. A sliding tip can still catch on an edge.

### Side contact

Use the [rounded hook](models/tools/pads.xml) for the flank trials. The 2 mm end has two 0.16 mm radius pads and a 0.09 mm radius bridge. A 0.10 mm radius stem meets the heel. The [original hook](models/tools/hook.xml) has a continuous 0.16 mm radius end. The new geometry separates the contact surfaces while keeping the original span and tip radius. Neither tool bends.

Approach the outside of the ring vertically with the shaft pitched 79° below horizontal. Wrist roll compensates for base yaw along the flank normal. Check the initial skew between the two pads against 0.1 µm. Aim at a bearing of 61° down from the crown. At a fixed contact angle θ the largest possible upward component per unit normal force is `0.70 sin(θ) − cos(θ)` for the assumed friction. This becomes positive above 55°. The friction cone permits an upward component here, but the ring can slide or unload first.

The [controller](src/simulation/extraction.cpp) approaches until 65 ms. Ramp the combined normal load request to 6 mN by 95 ms. Until 180 ms integrate the error between the requested and measured total normal load into a bounded position correction. This uses simulated contact forces, which would require a sensing strategy on hardware. Each servo moves the tool. The controller has no access to individual pad imbalance or mesh alignment.

The [solver](src/physics/extraction.h) shares compliance between segments touching the same pad. The tip and heel have independent springs and dampers. Transform the measured contact forces to world axes and project their reactions onto all six picker joints. Check the projection against the corresponding constraint rows within 10⁻⁹ N·m. Radial force uses the +X direction toward the center at the contact meridian. Positive vertical force lifts the ring.

For the 150–180 ms window, require continuous loading above 0.1 µN on each pad, mean force above 0.5 mN per pad, and combined mean within 10% of 6 mN. The inward and downward components must exceed 45% and 35% of total normal load respectively. Reject unintended contacts, overlap of 5 µm or more, strain of 5% or more and tip tracking error of 150 µm or more. Check a frictionless pass and a separate 150 µm vertical clearance pass. In the flank run, withdraw and require no load from 250 ms onward.

Require less than 10% change in each mean pad load and both signed force components on doubling the mesh, halving the timestep and rotating the mesh half an edge. Use the [same comparisons as the press test](#press-and-slide). The [launcher](cloud/gate.py) checks both private results and their source revisions before starting a lift.

### Scripted lift and retention

From the same preload, raise the tool 1.5 mm over 120 ms, then hold it still for 100 ms. Compare the rounded hook and [straight probe](models/tools/probe.xml). Move the contact radius 50 µm inward and outward in separate trials, adjusting height to stay on the same nominal surface. This varies the bearing. It does not simulate a pure positioning error.

Track the highest centerline point of the original 60° material arc near the picker. Count peak lift only while loaded. A temporary lift reaches 50 µm. Retention requires a rise of at least 0.5 mm and continuous contact throughout the 100 ms hold, with at most 0.1 mm loss in height relative to the tip. This slip measure follows the arc maximum and can switch material points. Repeat the force comparisons and require the same outcome under refinement. Compare loaded lift to the same 10% limit when either reading reaches 5 µm. Below that scale the contact tolerance limits interpretation.

Stop before second-arm capture if the picker cannot retain the ring. Keep C out of all trials.

### Probe clearance

Check the probe at 83° pitch. Use `replay` to reproduce the former 79° approach. Both runs repeat the 50 µm outward offset at 96 and 192 nodes. The [clearance check](src/physics/clearance.h) compares each tool part with the floor, cylindrical island and 128 faces of the rim. The tip is the spherical end cap. The shaft measurement covers the full capsule, including that cap. On the rounded hook, it includes the heel, bridge and stem. A capsule encloses the distant holder.

Distances are lower bounds. Between samples, assume linear motion of the capsule endpoints or box vertices. If the end gaps are `a` and `b` and the greatest point displacement is bounded by `d`, the swept gap is at least `(a + b − d) / 2`. Use the smallest bound over the stroke. Nonpositive clearance or any active rigid contact fails the trial. Record the first pair, time and magnitude of its solver reaction separately from force on the ring.

### Inward roll

The [roll](src/robotics/roll.h) keeps the 120 ms rise profile. Follow the unloaded circular cross section for the first 120 µm of rise and ease out over the next 240 µm. For the first 35 ms of ascent, trim the radial position toward 6 mN of inward force. Limit the correction to 40 µm and 2 mm/s. The force is measured, so the target can be exceeded. The `vertical` control uses the same preload and height profile with no inward motion.

Measure first loss of load and last contact from the start of the trial. A gap between them means the tool touched the ring again. Take the peak and mean signed upward force across the entire rise, including unloaded steps. For the radial peak include the hold too.

### Passive opposing finger

The [clip](models/tools/clip.xml) puts a 70 µm radius pad on either side of the cross section. Each finger slides against a 51 N/m spring and a 0.18 N·s/m damper. The drive commands only the arm. Contact spreads the pads from their 3.12 mm rest spacing. The springs push them back toward the center after they pass the equator. The baseline treats the 76 µm blades as rigid. The [next test](#blade-compliance) lets them bend.

From 5 to 150 ms, lower the pad centers from 1.06 mm above the ring centerline to 0.18 mm below it. Reject early rise of 0.5 mm, slide limits, blade contact with the ring or nonpositive swept clearance. Use the same overlap, tracking, strain and separate minimum pad-load limits as the fixed hook. Require net radial force below 15% of combined normal load. The opposing forces can cancel, so normalize the changes in net radial and vertical components by the combined reference load. Compare each pad against its own reference.

Check seating on both plates through 260 ms. Only then test the same 1.5 mm rise and 100 ms hold. Count a sample as loaded only when both pads exceed 0.1 µN. Repeat with no tool friction, a clear pass, a 50 µm radial shift in each direction and a shallow stroke that stops at the equator. For retained lifts, compare held height and mean upward force under refinement too. Limit slip differences to 10 µm, one tenth of the slip allowance.

### Blade compliance

The [blade model](models/tools/blade.xml) keeps both 51 N/m slides. Each blade has one passive hinge about its weak axis. Assume a 2.30 mm free length `L`, 720 µm width `b`, 76 µm thickness `t` and 200 GPa Young’s modulus `E`. The 180 and 220 GPa cases bracket that assumption. The rigid control uses the [original clip](models/tools/clip.xml).

For transverse tip force `F`, the small-deflection cantilever has `I = bt³/12`, tip displacement `FL³/(3EI)` and slope `FL²/(2EI)`. Set the hinge lever to `2L/3` and its torsional stiffness to `4EI/(3L)` to match both. The [C++ model](src/physics/blade.h) adds a small hinge armature to approximate the distributed blade mass. For the damped mount, set the modal damping ratio to one for the isolated leaf. This assumes a damper at the root. The first two blade recordings used 0.03. Neither value comes from a hardware test. The separate bench test loads both pads at 7 and 14 mN, then unloads them. It measures displacement relative to the slides and checks recovery to 0.1 µm.

The contact model accounts for the bending joint’s contribution to [MuJoCo’s discrete effective inertia](https://mujoco.readthedocs.io/en/stable/computation/index.html#numerical-integration) when setting pad impedance. The spring acts inside the contact solve. Measure blade motion independently of carriage travel. Estimate peak root bending stress as `3Etδ/(2L²)` from peak deflection `δ`. For an end-loaded beam the maximum difference between its cubic shape and this hinged approximation is `4δ/27`. Subtract that allowance from the minimum swept tool clearance. Reject a nonpositive result or a blade rotation of 35 mrad or more.

Check the mean deflection against the measured normal force divided by tip stiffness, allowing 10% for the loading direction and dynamics. Apply the existing 10% refinement limit to mean and peak bend as well. Compare the nominal stroke at 50, 25, 12.5 and 6.25 µs. Check the last halving separately. Repeat the frictionless seating trial at 12.5 µs. The hinge omits higher bending modes, torsion, plasticity and fatigue.

### Placement errors

Start 1.16 mm above the centerline to avoid initial overlap at combined offsets. Use 20 ms acceleration and braking ramps with a 3.153 mm/s cruise speed. Seat 180 µm below the centerline at 450 ms. Measure preload until 480 ms. For the lift, command 1.5 mm by 600 ms and hold until 700 ms. Apply wrist errors from reset through hold. Positive radial error moves outward, tangential error along +Y, depth error downward and pitch error toward vertical. Require both blades to clear the plate, no contact outside the pads and uninterrupted load **from lift onset**, including the entire 100 ms hold.

- `bend` checks seating on both plates before either lift sweep.
- `tolerance` checks ±50 µm radial and tangential shifts separately, ±25 µm depth and all four combinations of ±25 µm radial and depth error.
- `margin` checks ±0.5° pitch, ±50 µm depth and all four combinations of ±50 µm radial and depth error. Repeat the 50 µm outward case at 192 nodes and at 25 µs.

A numerical pass records valid measurements. Qualification also requires retention for every loaded lift case, excluding clear and frictionless controls. Report each failed case. The finite samples do not establish a continuous tolerance region.

### Shallow insertion limit

Start from the same 180 µm seat. A command 40 µm too high seats the pads 140 µm below the ring centerline. Run each [depth scan](src/physics/shallow.h) at the nominal radial position and at 50 µm inward and outward. Require both pads to stay loaded from 480 to 700 ms, a minimum rise of 0.5 mm throughout the last 100 ms, and slip of at most 100 µm. Slip is the largest decrease in the local ring height relative to the clip since the start of the hold.

- `depth` tests 35 through 50 µm above target in 2.5 µm steps. Use 96 and 192 nodes at 50 µs. Repeat all three 50 µm shallow cases with 192 nodes at 25 µs.
- `refine` repeats the full depth grid at 96 nodes with 25 and 12.5 µs steps.
- `threshold` repeats the 35, 40, 45 and 50 µm heights at 96 nodes and 6.25 µs. Add 37.5 µm outward and 42.5 µm at the other two radial positions.
- `damping` tests 3%, 25%, 50%, 100% and 150% of critical damping for the unloaded bending mode. Hold the section, mass, modulus, slide springs and pad friction constant. Compare a centered 40 µm height error at all four timesteps with a 50 µm outward and 50 µm high command at 50 and 12.5 µs.

Each scan starts with a recorded 96-node stroke at 50 µs. For each mesh, timestep and radial offset, report the largest passing height error and smallest failing one. Discard the bracket if any trial on that grid is invalid or if a pass follows a failure as height increases. Keep all rows for diagnosis. Compare matching physical inputs when changing one numerical setting. Count changes in the hold decision separately from the size of the metric changes. A small change in slip can cross the limit.

### Second-arm capture

The [script](src/physics/capture.h) mounts a second flexible clip on the right YAM. A 55° wrist and an offset rail put its pad centers 22.5° around the ring from the picker. Each clip has two independent slides and two bending joints. Bounded motors pull the slides apart. The springs close them when the motors unload. Each picker slide uses 51 N/m and each receiver slide uses 58 N/m. The receiver stem extends an extra 110 mm horizontally to clear the picker wrist. The holder, stem and slides are rigid. The blades use the same 200 GPa modulus and critical damping as the picker. Both tool centers follow the arm servos. The controller uses the known fixture pose and a fixed schedule.

| Time (ms) | Command |
|---|---|
| 0–480 | Insert the picker to 180 µm below the centerline. Let both pads settle. Open the receiver clear of the seal. |
| 480–700 | Lift 1.5 mm over 120 ms. Hold for 100 ms and check the [existing retention limits](#shallow-insertion-limit). |
| 700–850 | Lower the receiver to 950 µm above the initial centerline over 100 ms. Release its opening force over 30 ms. |
| 850–1000 | Spread the picker, withdraw it 1.7 mm and raise the receiver 350 µm. |
| 1000–1100 | Hold the receiver still. Measure both pad reactions, vertical force, picker residual, local height and slip. |

The [driver](src/simulation/capture.cpp) follows the original ring material under the receiver. For the half-edge shift it interpolates between the two bracketing vertices. Require at least 0.5 mm of local rise from 700 ms through 1100 ms, including the interval when the picker withdraws. Check each picker pad through 850 ms. Require at least 10 ms of uninterrupted load on all four pads before opening the picker. Both receiver pads must stay loaded through the end. Each must average at least 0.5 mN during the final hold, with positive mean upward force on the ring from the pair. The picker must unload below 0.1 µN and stay below that threshold throughout the hold. Require at least 0.5 mm of local rise throughout that hold and at most 100 µm of slip relative to the receiver.

Reject a slide stop, premature loading, unintended contact, a rigid strike or nonpositive corrected clearance on either tool. Keep overlap below 5 µm, absolute axial strain below 5%, tracking error below 150 µm and blade rotation below 0.035 rad. Each [pad pair](src/physics/extraction.h) has its own contact rows. Check their forces against the solver reactions on the corresponding arm and leaf joints.

**Receiver contact.** Leave the picker at 4000 N/m with a 300 µs contact time constant. Use 8000 N/m and 150 µs for the receiver. This keeps the nominal viscous coefficient `2 K τ` at 2.4 N s/m. The [pad model](src/physics/patch.h) distributes the reaction across adjacent contacts. These are simulation parameters. Neither the pads nor the groove have been calibrated against a real drop.

Test the need for support by parking the receiver 3.1 mm above the initial centerline (`open`) and by closing it with zero friction (`smooth`). Both must lose the ring after the picker unloads. Check that the frictionless pads carry load before release and lose it afterwards. A matched stroke with friction (`supported`) must hold. Use a 35 µs groove time constant on these drops and their matched control, since the normal 300 µs response allows excessive overlap on impact. Compare `supported` against `nominal` at 180 µm insertion with identical steps of 12.5 and 6.25 µs. The 800 and 1000 µm receiver height probes are diagnostic. Both must still pass the numerical checks.

In `slipout`, vary stiffness, time constant and picker opening duration independently. Keep the seven alternative settings and their faults in the results. Only `smooth`, `open`, `supported` and `nominal` evaluate the selected pad response and 40 ms opening. Check both slides at each physics step from 850 to 940 ms.

**Refinement.** Run the 180 µm target, 145 µm shallow limit and 145 µm with a 50 µm outward offset on the standard fixture. Start at 96 nodes and 25 µs. Double the mesh density and separately shift the mesh by half an edge. At 96 nodes compare the reporting step against 12.5, 6.25 and 3.125 µs. Check the last halving in each timestep sweep directly. Retain the 50 µs trial and report its bias against 6.25 µs separately. It must still capture and pass the numerical checks.

Require the same capture decision and less than 10% change in picker height and slip, peak bend, minimum height during transfer, receiver hold height and slip, each receiver pad load and mean upward force. Normalize force, bend and height errors to the refined value and slip error to the 100 µm allowance.

### Coordinated peeling

Both arms start a fresh trial with [spring clips](models/tools/blade.xml) on opposite sides of the ring. The left wrist uses 79° pitch. The right uses 55° with an 82.57 mm horizontal extension. Both use 51 N/m slides. The revised grip uses 40 kN/m pads with a 300 µs time constant. The handoff uses a different tool mount. Switching setups requires a reset. The [C++ script](src/physics/capture.h) commands the arm servos. It never writes a ring position or attaches the ring to a tool.

| Time (ms) | Command |
|---|---|
| 0–350 | Descend to 180 µm below the centerline. Ramp the opening force on each slide from zero to 14.28 mN between 5 and 50 ms. Vary the left placement alone. |
| 350–480 | Stop both wrists. Ramp the opening force to zero by 435 ms. Require both pairs loaded from 450 ms. |
| 480–850 | Lift the left clip 1.5 mm in 120 ms. Measure its first 100 ms hold. Keep the opposite side seated. |
| 850–1250 | Raise both clips to a total 6 mm above their seated poses. The right clip catches up as the left continues. |
| 1250–1350 | Hold still. Track the same material point at each clip and measure slip, loads and clearance. |

The [clearance test](src/physics/peel.h) intersects each edge of the loop with a plane one tube radius above the plate. It counts the fraction of the original circumference above that plane, interpolating where an edge crosses it. The signed gap is the lowest point of the whole tube relative to the plate top. The 0.5 mm margin must hold at every solver step for the final 100 ms. A temporary lift or partial peel cannot pass.

Keep the handoff limits on strain, overlap, tracking, blade bend, slide travel and corrected tool clearance. Check for contact on both pads of each clip, at least 10 ms of shared load before the second lift, continuous grip during the peel, positive combined mean support and no more than 100 µm of downward slip relative to either wrist during the final hold. Also check the initial picker hold against its original limits.

Use 6 mm at the default ratio of 1 for the primary trials. Vary the stroke and the [frictional impedance ratio](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option-impratio) in separate controls. The elliptic solver can allow slow sliding under load. Increasing the ratio stiffens the tangential response. Both friction coefficients stay fixed. Treat any dependence on this setting as a simulation limitation.

Compare ratios 5, 10 and 20 with the default at nominal placement. Require full clearance at each ratio and less than 10% change using the scales below. With the coordinated rise disabled, require both grips to hold and the ring to remain seated.

Repeat the target, shallow and shallow outward placements with 192 nodes and with a half-edge shift at 25 µs. At 96 nodes compare 25, 12.5 and 6.25 µs, including the last halving. Require clearance in each trial and less than 10% change. Normalize time to the 400 ms stroke, force to the 9.81 mN ring weight, slip to the 100 µm allowance, and height, gap and bend to the reference values. The reference is the denser or shifted mesh, the smaller step, or ratio 1.

### Grip loss and floor impact

The [original pad](STATUS.md#coordinated-peeling) had a stiffness of 4 kN/m. Reproduce the failed stroke at 25, 12.5 and 6.25 µs. At each finer step, shorten the floor time constant from 300 to 26 µs from reset. Keep the walls and pads unchanged. The floor response remains above the solver minimum of two steps.

Monitor all four normal forces. Mark the first reading at or below 0.1 µN after the coordinated rise starts. Record when all four pads are unloaded together and when the ring contacts the floor again. Either can happen first. A fault after release still invalidates the run.

The [pad model](src/physics/patch.h) gives nominal damping of 2kT for stiffness k and time constant T. At 300 µs, compare 4, 8, 12, 16 and 40 kN/m. Try 16 kN/m at 75 µs to keep the original damping and 4 kN/m at 1200 µs to keep the original stiffness. Keep passive descent through 450 ms for these `peelpad` comparisons.

In `peelseat`, finish descending at 350 ms with the same 180 µm target. Compare the passive slide with the revised command on that same path. A force of 14.28 mN balances a 51 N/m spring displaced by 280 µm. This is an equilibrium estimate. The slide travel and actual pad forces come from the dynamics. Both clips receive the same command even when the left placement is wrong. Keep all opening forces at zero during both lifts and holds.

Test the 40 kN/m pads at 150 and 300 µs and repeat the lower stiffness cases. Vary the solver ratio separately on the selected pair. The stroke and friction coefficients stay fixed. These are simulated contact parameters. A real pad needs force and slip measurements under load.

### Tray transfer

Continue the [coordinated peel](#coordinated-peeling) without resetting the ring. At 1.35 s, raise both wrists another 14 mm over 350 ms. Then translate both by (50, 150) mm over 2.3 s and hold for 100 ms. Both lifts and the crossing start and end at rest. The [arm controller](src/robotics/contact.h) solves for each wrist pose every millisecond along the commanded path and interpolates joint targets. The wrist orientation stays fixed. The script ends with both clips closed.

The [tray check](src/physics/tray.h) reads the four inner faces and the rim from the model. The opening spans 24–186 mm in X and 123–225 mm in Y. Aim near the approach corner to limit arm travel. Check all ring vertices including the tube radius. Require at least 0.5 mm above plate height after the peel, 2 mm above the rim throughout the crossing and hold, and 2 mm inside every wall during the hold. Keep the mean node position within 1 mm of the XY target throughout the hold.

Require the peel to pass, all four pads to stay loaded from 450 ms onward and positive combined mean support during the final hold. Limit downward slip at either wrist during that hold to 100 µm. Report cumulative downward drift from 1.35 s separately. Check contacts and margins every simulation step. Any contact with the ring outside the plate and four pads invalidates the run, even if the final position looks right.

Keep the 180 µm insertion target. On the left, also test 145 µm at the nominal radius and 50 µm to either side. Use half the XY travel as a negative control. The ring must stay gripped and stop outside the opening. Repeat the full nominal motion at impedance ratio 5. Use ratio 1 for primary trials.

Repeat the nominal, shallow and shallow outward placements at 192 nodes and with the 96-node mesh shifted half an edge. At 96 nodes halve the timestep from 25 to 12.5 and 6.25 µs. Require arrival and less than 10% change, including the last halving. Scale differences in gap, inset, peak bend and peak joint speed by the refined value, XY error by 1 mm, slip by 100 µm and each side’s support by the ring weight. Compare drift separately.

### Tray release

Continue from the [loaded hold](#tray-transfer) at 4.1 s in the same simulation. [Lower both wrists](src/physics/capture.h) by 19.5 mm over 300 ms. Keep all four pads loaded through 4.4 s. Ramp the opening force on each slide to 19.38 mN over 0.4 ms. Command both wrists up 12 mm from 4.44 to 4.60 s. The times are fixed. Contact measurements determine the outcome.

The [release check](src/physics/deposit.h) records when all four pad forces first fall to 0.1 µN or less. Record any subsequent load above that threshold. Require zero pad overlap as well as low force for separation. Reject any renewed overlap or load after separation. Measure downward center-of-mass speed when upward tray support first exceeds 0.1 µN. This must happen after separation.

Use a 13 µs contact time constant on the tray base. Keep the ring friction and impedance there. From 4.4 s onward, divide the simulation step by four to resolve impact. Require less than 5 µm of contact overlap, less than 5% strain, less than 150 µm of tracking error and no unintended contact throughout the episode. Include the tube radius when checking the 2 mm inset from all four walls from 4.1 s onward.

Inspect the last 100 ms at every step.

- Keep the ring at least 2 mm below the rim. Limit every node to 5 mm/s and require mean vertical support within 5% of the ring's 9.81 mN weight.
- Measure the lower pad surface of each tool. Require at least 10 mm of rise since opening and 10 mm of vertical clearance above the whole ring.
- Start with all 128 vertical probes blocked in the groove. Require zero hits throughout inspection. Also reject any ring segment whose radial and vertical bounds could intersect the channel between probes. This test uses simulator geometry.

Repeat the four transfer placements. Keep the clips closed as one control. Open them without lifting the tools as the other. Require `held` and `blocked` respectively, even when the groove is empty.

Repeat the three primary placements with the same mesh and timestep changes as the transfer. At 12.5 µs repeat the shallow outward placement on both the denser mesh and the shifted mesh. Compare each to the unshifted 96-node loop at that same timestep. Require every deposit to pass and each change to stay below 10%, including the last timestep halving. Compare flight duration, impact speed, wall and rim margins, tool retreat and tip clearance relative to the refined value. Scale changes in separation time by the 0.4 ms opening ramp, peak settling speed by 5 mm/s and mean support by 9.81 mN. Check peak overlap separately against the absolute limit.

## Planned extraction trial

Reset from a recorded seed and let the ring settle. Move the left tool into the groove, lift and hold for a fixed interval. Measure slip. Close the right gripper on the loop, transfer tension gradually and peel the remaining circumference free. Release over the tray. Withdraw the tools, inspect the groove and compare the decision with simulator truth. Bound retries and flag uncertain cases for human review.

Compare a straight probe, bent and rounded hooks, closing finger, wedge and coordinated pinch. Vary tip radius, angle, offset, depth, speed, hold time, capture direction and closing force. Test exact geometry first. Repeat with cameras and joints alone to isolate perception errors.

## Control loop

```text
Windows → Modal worker
              ┌──── bounded joint targets ──────┐
              ↓                                 │
            MuJoCo → RGB + joints → script, replay, mock or π0.5
              └──── ground truth → evaluator → private report
```

C++ handles physics, inverse kinematics, controls, collision checks, rendering and scoring. Python runs Modal, OpenPI, dataset conversion and reports. Keep inference beside the simulator. At 100 µs per step, a 20 s trial takes 200,000 physics steps. Only exchange observations and actions at control boundaries.

The [pinned Menagerie model](cloud/yam.py) is the MIT-licensed linear 4310. Each arm has six position servos and two coupled finger slides. [The controller](src/robotics/arms.h) solves planar inverse kinematics at a fixed 45° pitch, checks both grasp sites against the model and feeds desired joint rates and uncompensated load into the position targets. Targets slew by at most 1.5 rad/s. The normalized gripper value is the mean of both slides divided by 47.5 mm, clipped to [0, 1]. Peak force is the largest resultant at any one active arm contact.

The state and command traces each contain 14 values. The inspection tiles are 320 × 180. The policy uses larger views. The joint and image tests cover the simulated station. Exact calibration against the recording rig is still open.

## Test π0.5

Start with the [recording audit](docs/data.md#yam-recordings). Pin the dataset revision and check the order, units and timing of all three views and both arms. Compare a 16-step prediction on a public YAM observation with the recorded actions and a constant-pose predictor. The single observation checks the adapter. Only closed-loop trials measure task success.

[Robocurve](https://huggingface.co/robocurve/pi0.5-yam) trained on blocks, packing and cables. Its published test compares predicted and recorded actions. Measure closed-loop performance separately. Review Gemma terms and data provenance before redistribution.

- Match the [adapter](https://github.com/robocurve/inspect-robots/blob/main/examples/pi05/serve_pi05_yam.py) and [joint conventions](https://github.com/robocurve/inspect-robots-yam#joint-space-vectors). Supply text and synchronized 640 × 360 RGB frames from overhead and both wrists. Pack six joint angles in radians and one gripper value per arm, left first, 0 closed and 1 open.
- Load [OpenPI](https://github.com/Physical-Intelligence/openpi) with JAX, Orbax weights and checkpoint normalization. Confirm camera projection, orientation, color order and timing. At [224 × 224 input](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/src/openpi/training/config.py#L115-L127), 0.05 mm spans 0.11 pixels over a 100 mm field.
- Each prediction contains 16 × 14 absolute targets at 30 Hz, about 0.53 s. Test shorter windows with fresh observations. Verify reaching, block handling and two-arm coordination before running the unchanged model on A and B.

### Closed-loop evaluation

The [native policy runner](src/simulation/policy.cpp) reads state in left then right order. [Joint positions](src/robotics/policy.h) use radians and a normalized aperture after each arm. The right base already includes its half turn. Both arms slew at most 1.5 rad/s in target space. The model never sees contact signals, scores or the overview camera.

- **Stock fingers.** Divide the mean slide position by 47.5 mm. Send the requested aperture to the position drive. Check opposing yaw changes while closing only the left hand and opening the right.
- **Clips.** Hold each mounting gripper at 45% and divide mean clip travel by 380 µm, clipped to [0, 1]. One opening command sets both slide motors on that arm from passive closure to 19.38 mN each. A measured aperture under load can differ from the request. This maps the checkpoint's aperture channel onto a tool it has never been calibrated against.
- **Images.** Render the top and two wrist views at 640 × 360. Check the camera mount, axes, channel order, vertical flip, nonblank pixels and distinct views. Copy the RGB arrays before adding replay labels. These tests validate the simulated views. The training cameras' exact poses and appearance can differ.
- **Inference.** Send observations over local pipes to [OpenPI](cloud/pi05.py). Use checkpoint quantiles, padded 224 × 224 images, discrete state tokens and ten denoising steps. Invert normalization and take the first 14 channels from all 16 rows. Schedule absolute targets on the nearest physics tick to each 30 Hz boundary. Simulation pauses during inference. Replay the same targets after reset and require identical recorded states and measurements.
- **Simple tasks.** Start with stock fingers and a free red cube. Allow three seconds per instruction with four actions per observation. Check whether the left grasp site comes within 50 mm of the cube center, the cube rises over 20 mm for 100 ms in contact with both left fingers, or both grasp sites exceed 230 mm above the bench, respectively. Use the same clock, reset and servo limits for the scripted controls. Only those controls have the cube position built into their path.
- **Extraction.** Start at the nominal pre-insertion pose with the same loop and clips as the script. Run up to five seconds at 6.25 µs per step. Pair seeds 0 and 1 with windows of four and sixteen actions on each plate. Use one instruction throughout. Treat the first guard stop as the end of the attempt. Report numerical faults separately. The [evaluator](src/physics/policy.h) scores engagement, 100 ms retention, 10 ms shared load, full clearance, arrival and deposit by event order. It does not assume scripted timestamps.
- **Guard replay.** Reuse the original four-action-window traces. At seed 0 play just the first target at 6.25, 3.125 and 1.5625 µs. At seed 1 replay the first 19 commands at the original timestep on both plates. Require identical traces at the original step and identical starting states and targets at the finer steps. Read the active pair before recomputing the terminal pose. Keep all the original stop limits. These replays test the cause and timing of stops. They add no policy trials.

### First command refinement

Keep the [original runs](STATUS.md#pretrained-yam) intact. Use the same command tapes for these controls.

1. Replay the left outer tip strike at seed 0. Compare speed, depth and normal load at the original stop sample. Keep the 5 µm overlap limit. Require the same decision at 0.78125 and 0.390625 µs on 96 and 192 nodes with both aligned and half-edge offsets. Report the peak and impulse sensitivity separately.
2. Replay 19 commands at seed 1. Measure the projected image margin of each ring node including its radius. Compare the original right wrist lens with 75% focal length. Repeat the wide view with a 1 mm stop between camera housings. Measure the gap at every observation and at intervals of at most 250 µs. A sampled stop has no model of braking distance.
3. Check [moving YAM recordings](docs/data.md#yam-recordings) against the stock simulation at the recorded joint poses. Compare raw predictions with holding the observed pose on the same 16 targets. Report joint angles and normalized aperture separately.

For the paired rerun, use the original lenses, prompts, weights, seeds and feedback windows. Enable the housing stop. Subdivide each of the first 5,333 physics steps into 16 parts. Resume 6.25 µs steps at 33.33125 ms. This preserves the 30 Hz sampling grid and limits the finer solve to the first action. Check the seed 0 transition against a CPU replay on each plate. If the initial prediction changes, run the mesh sweep on the new target too. Count any later numerical stop separately.

### First prediction repeatability

Run each plate at seeds 0 and 1 with both first-command clocks. The [C++ runner](src/simulation/policy.cpp) stops after one command and repeats the same target from reset. Keep the prompt, checkpoint, optics, 96-node mesh, action window and initial joint positions fixed.

[Trace the sampler](cloud/pi05.py) on the pinned [OpenPI inference path](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/src/openpi/policies/policy.py#L62-L93). Record SHA-256 digests of each raw view, joints and prompt, the processed views, masks, state, tokens, sampled noise, normalized actions and final 16 × 14 targets. Repeat each call without tracing at the same seed.

The [worker](cloud/repeat.py) sets `--xla_gpu_autotune_level=0` before JAX starts. [XLA autotuning](https://openxla.org/xla/determinism) uses runtime measurements to choose kernels. Repeat inference with default settings in a separate process on exactly the same input bytes. Only the fixed configuration drives the diagnostic. Preserve the original benchmark.

Require identical inputs for both configurations and exact repeats with autotuning off, across workers and between clocks. Report default repeatability separately. Compare maximum absolute joint and aperture differences for the first command and the entire prediction. These checks cover reset only.

## Train and compare

First check [scripted episodes](docs/data.md#scripted-episodes) with [guarded replay at 30 Hz](STATUS.md#guarded-command-replay). Record the controller and its command preview with each verdict. Require a complete replay with the same start, clear groove, stable deposit and withdrawn tools before counting a scripted success as an executable demonstration. Keep failed approaches and negative controls separate.

Use the [data source and architecture plan](docs/data.md) to choose public demonstrations. Keep the checkpoint's training and selection sessions out of the independent benchmark. Vary public data separately from the architecture, and report outcomes for the task-only comparison first.

Record synchronized frames, commanded and executed actions, joint positions and velocities, tool pose, contacts, deformation, outcome, seed and configuration. Keep evaluator-only measurements out of policy inputs. Store proprietary demonstrations privately. Check timing by loading one episode end to end. The checkpoint describes LeRobot v3 data while [its OpenPI revision](https://github.com/Physical-Intelligence/openpi/blob/15a9616a00943ada6c20a0f158e3adb39df2ccac/pyproject.toml#L67) pins [LeRobot v2.1](https://github.com/huggingface/lerobot/blob/0cf864870cf29f4738d3ade893e6fd13fbd7cdb5/lerobot/common/datasets/lerobot_dataset.py#L72).

Group related trials by scenario and seed before splitting. The [pilot](docs/data.md#demonstration-pilot) holds out paired A/B placements. Keep its mixed physical variations and scripted release corrections separate. Collect operator corrections and reviewed policy successes as distinct sources. Label failed attempts and link them to the corresponding recoveries.

The [adapter check](STATUS.md#action-expert-lora) covers one update on the first five A/B training placement pairs. The [paired comparison](STATUS.md#paired-validation) measures engagement and guard stops against the original checkpoint on identical validation starts. The [continued adapter](STATUS.md#approach-training) uses the same demonstrations and additional approach windows. The [command swaps](STATUS.md#clip-slide-isolation) isolate the first four commands. The [tool paths](STATUS.md#arm-trajectories) compare both arms with successful scripted deposits at matched solves. The [preview swaps](STATUS.md#arm-target-preview) isolate the first three arm targets with gripper commands held fixed. The [two-target handoff](STATUS.md#two-target-arm-handoff) compares three scheduled replans against the unmodified policy and a verified script. [Replaying the first prediction](STATUS.md#handoff-contact-refinement) separates the persistent floor overlap on A1 from a clearance stop on B1. [A progressive floor](STATUS.md#handoff-impulse-and-floor-response) exposes the A1 slide limit. Keep numerically invalid transitions out of policy scoring and force measurements out of training until the mesh sensitivity is resolved. Keep the sixth pair in training for later runs. Expand to 25, 50 and 100 demonstrations as results warrant. Compare scripted, untouched, adapted, recovery-trained and hybrid controllers on identical held-out cases. In the hybrid, the policy selects the approach and a precision controller handles contact.

Report each stage from engagement to deposit, interventions, recovery rate, false clears, time, peak force, plate contact, inference latency and compute per success. Include sample counts, uncertainty, invalid runs and exclusions. Use synchronized replay to inspect failures. Keep reviewed station recordings on GitHub Releases, traces in Modal and selected model and dataset revisions in private Hugging Face repositories. Only reviewed summaries and [artifact records](ARTIFACTS.md) belong in Git.
