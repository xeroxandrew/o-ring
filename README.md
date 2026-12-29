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

## Reproduce the reference

The first [verified run](STATUS.md) used Python 3.12, Modal SDK 1.7.1 and MuJoCo 4.2.0. [The worker](cloud/worker.py) fetches the official Linux x86-64 release by version and checks the archive SHA-256. It uploads only seven named code, fixture and test files. The Python base image and Debian package revisions can change over time.

### Offline checks

```powershell
.\.venv\Scripts\python.exe -B -m unittest discover -s tests -v
.\.venv\Scripts\python.exe -B -m cloud.artifacts list
```

These tests use synthetic data for the Python modules. They start no worker and cannot validate native contact dynamics. To rerun the first verified source revision, use commit `50e51bf078a02d248680975e7846da1634e49ed3` in a clean checkout. Check the current index on `main` for previously recorded results.

### Cloud launch

1. Sign in via the Modal CLI's browser flow. For a new profile, `.\.venv\Scripts\modal.exe token new` opens the provider's sign-in page. Keep terminal output private. Never copy credentials into this repository.
2. Check [resource rates](https://modal.com/pricing), eligible credits, [workspace controls](https://modal.com/docs/guide/budgets) and storage allowances. Obtain explicit approval for the allocation. Set up the private operating limits described below.
3. Review and commit the sources. The launcher refuses a dirty checkout. The first run chooses a random private volume name and records it in the ignored settings directory. Keep the same workspace, environment and local settings across launches.
4. Estimate first. Only the second command below starts work. A successful run writes sanitized metadata into the local index for review. Reconcile again after provider metering has settled.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch estimate
.\.venv\Scripts\python.exe -B -m cloud.launch run
.\.venv\Scripts\python.exe -B -m cloud.launch reconcile
```

Each invocation allows one reference experiment with one CPU worker, two physical cores, 8 GiB of RAM, no GPU and no configured retries. The startup and execution limits are 120 s and 300 s with a 2 s scale-down window. CTest runs additional short trajectories to check replay and rejection. A platform restart or image build may add resources. Timeouts alone cannot bound charges.

### Private operating limits

Create `.private/limits.json` outside tracked content. Use a flat JSON object containing these keys. No credentials belong in this file.

| Keys | Meaning |
|---|---|
| `approved_until_utc`, `overage_checks_passed` | ISO 8601 timestamp with UTC offset before the next credit or billing boundary, and a Boolean that records manual verification of account safeguards |
| `allocation`, `lifetime_limit`, `verified_credit` | Approved phase amount, hard lifetime ceiling and currently available eligible credit at baseline |
| `workspace_limit`, `cycle_baseline` | Provider's gross usage limit and workspace metered total at the start of the phase |
| `cpu_second`, `gib_second` | Current unit rates per physical core-second and GiB-second |
| `overhead_reserve`, `per_run_reserve` | Extra provision for builds, restarts, network and storage, and the full reservation including bounded worker time |
| `max_runs` | Maximum positive integer count of launches authorized for this experiment |

Use consistent units. Amounts must be nonnegative, current and privately reviewed. The launcher checks live workspace usage against reservations and stops on net charges, stale authorization or insufficient headroom. Gross readings include other workspace activity and can lag. Reservations survive failed launches and reconciliation. Investigate any interrupted run and its lock before resuming. Keep the append-only private ledger across billing cycles. There is no public deployment, scheduled task or GitHub workflow.

### Native test sequence on the worker

The cloud worker supplies the dependency and isolated output directories. These equivalent commands are for a prepared Linux environment with `MUJOCO_ROOT` pointing at the extracted distribution. The desktop needs no native toolchain.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build --parallel 2
ctest --test-dir build --no-tests=error --output-on-failure
build/oring_reference --output-dir runs/reference
python -m cloud.report runs/reference
```

Use a fresh output directory each time. The experiment exits unsuccessfully if the analytical or settling checks fail. A private bundle is registered only after CTest and the reference both pass. See [artifact commands](ARTIFACTS.md) for verification and individual retrieval.
