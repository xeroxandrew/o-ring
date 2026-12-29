# O-ring Robotics

A simulation study of industrial seal removal with two I2RT YAM arms. The engineering question is whether a tool can lift and retain recessed rubber long enough for a second arm to capture it. The learning question is whether task demonstrations improve closed-loop results over a scripted controller and an unchanged π0.5 checkpoint.

[Research plan and architecture](PLAN.md) · [Milestones](ROADMAP.md) · [Tested status](STATUS.md) · [Artifact access](ARTIFACTS.md)

## First experiment

The reference scene is a rigid sphere falling 50 mm onto a plane. We know when it should hit the floor from gravity and distance alone. Testing that prediction, then disabling the floor and checking that the evaluator rejects the run, gives us a small test of the entire simulation and reporting path before introducing any rubber or arms.

Simulation only. No robot drivers, hardware control, public inference service or automatic cloud jobs.

## Source and publication

Work from the checkout root in PowerShell. The Windows client requires Python 3.12, Git, GitHub CLI and the Modal SDK. Build the native simulator remotely. Do not put large assets, provider identifiers or credentials into the checkout's public files.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r cloud/requirements.txt
.\scripts\install-scanner.ps1
git config --local core.hooksPath .githooks
```

Set the repository-local Git name to the GitHub handle and use the corresponding [GitHub no-reply address](https://docs.github.com/en/account-and-profile/reference/email-addresses-reference). Authenticate through provider-native flows. Verify secret scanning and push protection in the repository settings.

The publication allowlist names individual files. Review changes to it like source code. The hooks check the index, author and committer identities, sensitive patterns, file sizes, file types and Gitleaks. The push check also inspects the complete history reachable from the outgoing branch. It only permits fast-forward updates of `main` to `origin`. A missing check blocks publication. Review the staged diff and outgoing commits manually as well.

```powershell
git diff --cached
.\.venv\Scripts\python.exe -B scripts/publication.py staged
# After a reviewed commit
.\.venv\Scripts\python.exe -B scripts/publication.py audit
```

If a credential is discovered, pause publication, revoke or rotate it, and review the affected files and outgoing history. Keep the investigation private. Never bypass a failed check.
