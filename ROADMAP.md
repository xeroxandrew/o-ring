# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md) · [Data sources and training options](docs/data.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Both arms reach and hold the inspection pose. The hook and probe pass the [press and slide tests](STATUS.md#mesh-convergence) on A and B, including mesh, timestep and alignment checks.
3. **Extraction.** The [scripted deposit](STATUS.md#tray-release) passes on A and B, including settling, withdrawal and a geometric groove check. Camera inspection and recovery remain open. Measure pad response and check the narrow insertion clearance before hardware trials.
4. **Pretrained policy.** The [first contact decision](STATUS.md#first-contact-and-camera-calibration) holds on both plates. The frozen checkpoint missed all three stock tasks and engaged neither ring. [Moving YAM observations](STATUS.md#moving-yam-observations) support the gripper signs. Preserve the original benchmark. [First predictions matched](STATUS.md#first-prediction-across-workers) across four workers with GPU autotuning off. Use the same setting across policies. Test longer rollouts separately and treat peak loads as mesh dependent.
5. **Demonstrations.** The [outward clearance check](STATUS.md#outward-clearance) passed on both plates. The [scripted pilot](STATUS.md#demonstration-pilot) has 12 training episodes, four for validation and four for testing. Both release retries have matched controls. Keep the mixed physical variations separate. Human O-ring corrections are still missing.
6. **Adaptation.** The [first update](STATUS.md#action-expert-lora) and [48 more approach updates](STATUS.md#approach-training) both passed independent reload checks. Neither adapter engaged the ring. The [slide traces](STATUS.md#clip-slide-isolation) show that swapping clip commands alone leaves early stops on A1 and both B starts. Compare each tool path with the scripted approach and trace A2 across replans before training again. Check inference against the 133 ms replan interval. Keep the test placements sealed through model selection. Compare skill selection and public examples separately.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
