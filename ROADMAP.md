# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md) · [Data sources and training options](docs/data.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Both arms reach and hold the inspection pose. The hook and probe pass the [press and slide tests](STATUS.md#mesh-convergence) on A and B, including mesh, timestep and alignment checks.
3. **Extraction.** The [scripted deposit](STATUS.md#tray-release) passes on A and B, including settling, withdrawal and a geometric groove check. Camera inspection and recovery remain open. Measure pad response and check the narrow insertion clearance before hardware trials.
4. **Pretrained policy.** [Camera and joint checks passed](STATUS.md#pretrained-yam). The frozen checkpoint missed all three stock tasks and never engaged the ring on A or B. Resolve the timestep sensitivity at first contact. Compare camera and gripper calibration against moving YAM recordings before collecting demonstrations.
5. **Demonstrations.** Audit the licenses, overlap and timing of compatible public teleoperation sessions. Round-trip one episode through the training loader. Freeze the splits and collect private successes, corrections and recoveries.
6. **Adaptation.** Check LoRA support. Compare direct adaptation and learned skill selection against the frozen baselines. Test the effect of adding public examples separately on the same held-out cases.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
