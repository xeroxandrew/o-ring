# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Both arms reach and hold the inspection pose. The hook and probe pass the [press and slide tests](STATUS.md#mesh-convergence) on A and B, including mesh, timestep and alignment checks.
3. **Extraction.** The [scripted lift](STATUS.md#scripted-lift-and-retention) lost contact on both plates. Identify the rigid contact in the outward probe case on B. Compare a controlled inward roll with vertical withdrawal and consider a closing finger. Require 0.5 mm of loaded rise for 100 ms before attempting capture, peel and deposit.
4. **Pretrained policy.** Check the camera and joint mappings on simple tasks, then evaluate π0.5 on extraction before training.
5. **Demonstrations.** Round-trip one episode through the training loader. Freeze the splits and collect successes, corrections and recoveries.
6. **Adaptation.** Test LoRA on increasing subsets. Compare controllers on the same held-out cases, with and without recovery examples.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
