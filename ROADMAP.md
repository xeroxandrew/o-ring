# Roadmap

[Results](STATUS.md) · [Experiment design](PLAN.md)

1. **Reference.** Drop a sphere through 50 mm on a remote worker. Check impact time, reject a missing floor and retrieve the replay.
2. **Workstation.** Calibrate both arms, grippers and cameras. Test joint tracking, replay and ring contact on plates A and B. Check convergence under load.
3. **Extraction.** Compare tools and offsets. Measure slip during a hold, then try a second-arm capture, peel and deposit. Stop here if the tool cannot retain the seal.
4. **Pretrained policy.** Check the camera and joint mappings on simple tasks, then evaluate π0.5 on extraction before training.
5. **Demonstrations.** Round-trip one episode through the training loader. Freeze the splits and collect successes, corrections and recoveries.
6. **Adaptation.** Test LoRA on increasing subsets. Compare controllers on the same held-out cases, with and without recovery examples.

Keep plate C out of tuning. Open it only after the numerical checks pass and the evaluation protocol is fixed.
