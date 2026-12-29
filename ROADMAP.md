# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Both arms reach and hold the inspection pose. The hook and probe pass the [press and slide tests](STATUS.md#mesh-convergence) on A and B, including mesh, timestep and alignment checks.
3. **Extraction.** Both plates passed the [scripted handoff](STATUS.md#second-arm-capture) at the target and shallow limit. Resolve [receiver contact](https://github.com/xeroxandrew/o-ring/issues/21) and [timestep bias](https://github.com/xeroxandrew/o-ring/issues/22) before testing peeling and deposit.
4. **Pretrained policy.** Check the camera and joint mappings on simple tasks, then evaluate π0.5 on extraction before training.
5. **Demonstrations.** Round-trip one episode through the training loader. Freeze the splits and collect successes, corrections and recoveries.
6. **Adaptation.** Test LoRA on increasing subsets. Compare controllers on the same held-out cases, with and without recovery examples.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
