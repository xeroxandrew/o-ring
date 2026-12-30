# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md) · [Data sources and training options](docs/data.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Both arms reach and hold the inspection pose. The hook and probe pass the [press and slide tests](STATUS.md#mesh-convergence) on A and B, including mesh, timestep and alignment checks.
3. **Extraction.** The [scripted deposit](STATUS.md#tray-release) passes on A and B, including settling, withdrawal and a geometric groove check. Camera inspection and recovery remain open. Measure pad response and check the narrow insertion clearance before hardware trials.
4. **Pretrained policy.** The [first contact decision](STATUS.md#first-contact-and-camera-calibration) holds on both plates. The frozen checkpoint missed all three stock tasks and engaged neither ring. [Moving YAM observations](STATUS.md#moving-yam-observations) support the gripper signs. Preserve the original benchmark. [First predictions matched](STATUS.md#first-prediction-across-workers) across four workers with GPU autotuning off. Use the same setting across policies. Test longer rollouts separately and treat peak loads as mesh dependent.
5. **Demonstrations.** The [recorder and loader](STATUS.md#scripted-collection) passed on A and B. The [30 Hz replays](STATUS.md#guarded-command-replay) passed all eight placements and rejected all four controls. Check the outward clearance on fresh starts and a finer timestep before scaling. Audit public sessions, freeze independent splits and collect teleoperated corrections and recoveries.
6. **Adaptation.** Check LoRA support. Compare direct adaptation and learned skill selection against the frozen baselines. Test the effect of adding public examples separately on the same held-out cases.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
