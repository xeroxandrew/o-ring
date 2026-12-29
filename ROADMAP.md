# Roadmap

The [research plan](PLAN.md) explains the mechanics, AI interface and evaluation design. [Status](STATUS.md) records what has actually been tested.

| Phase | Work | Evidence needed to advance |
|---|---|---|
| 1 · Reference | Secure Git publication, remote C++20 build, headless MuJoCo and artifact retrieval | Launch from Windows, pass CTest, verify a retrieved report and reconcile the run privately |
| 2 · Workstation | Verify YAM variant and licenses, build dual-arm MJCF, cameras, IK, control, flexible ring and tools | Replayable motion, measured contact behavior and convergence on A and B |
| 3 · Mechanics | Sweep tool geometry, offsets, retention holds, coordinated capture and peeling | Credible retained lift and extraction evidence, with failure classifications and contact analysis |
| 4 · Pretrained policy | Validate mock, replay and π0.5 on simple tasks, then measure untouched weights | Reproducible closed-loop baseline with a verified observation and action mapping |
| 5 · Data | Record successes, failures and corrections, randomize conditions, separate privileged data | One full training loader round-trip followed by a private, verified dataset and frozen splits |
| 6 · Adaptation | Test LoRA and progressively larger demonstration sets, compare recovery and hybrid strategies | Paired evaluation with uncertainty and an honest assessment of transfer limitations |

Hold plate C out until numerical validation and protocol freeze. Keep all work in simulation. Do not proceed to expensive training when retention, integration or physical validity remains unresolved.
