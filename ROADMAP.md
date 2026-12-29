# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md)

1. **Reference.** The sphere drop and missing-floor regression pass on the remote worker.
2. **Workstation.** Approach, reset and free-space tracking pass on A and B. Next, measure tool deflection under load, sliding friction and contact at sector boundaries. Check sensitivity to tool angle and ring orientation.
3. **Extraction.** Compare tools and offsets. Measure slip during a hold, then try a second-arm capture, peel and deposit. Stop here if the tool cannot retain the seal.
4. **Pretrained policy.** Check the camera and joint mappings on simple tasks, then evaluate π0.5 on extraction before training.
5. **Demonstrations.** Round-trip one episode through the training loader. Freeze the splits and collect successes, corrections and recoveries.
6. **Adaptation.** Test LoRA on increasing subsets. Compare controllers on the same held-out cases, with and without recovery examples.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
