# Contributing

Keep each change small enough to reproduce independently.

- **Issue.** Give the smallest failing command, revision, expected result and observation. For physics bugs, include the fixture, timestep, seed if applicable and measured error with units.
- **Branch.** Use `type/lowercase-slug`, for example `fix/gripper-travel`. Types are `fix`, `feat`, `docs`, `test`, `refactor`, `perf` and `chore`.
- **Commit and PR.** Name the scope and behavior, for example `fix(control): respect the gripper travel limit`. Link the issue. Explain the cause, what changed and what remains untested. Give exact commands and outcomes on the final revision. Distinguish earlier runs and retries. Link the public artifact ID for a measured result.

## Set up the checks

Use Git, GitHub CLI and the [Python environment](docs/cloud.md) from the checkout root in PowerShell. Set your local Git name to your GitHub handle and email to its [GitHub no-reply address](https://docs.github.com/en/account-and-profile/reference/email-addresses-reference).

```powershell
.\scripts\install-scanner.ps1
git config --local core.hooksPath .githooks
.\.venv\Scripts\python.exe -B -m unittest discover -s tests -v
```

## Before publication

Review each new path in [the allowlist](scripts/public-files.txt). Keep credentials, local paths, private identifiers, billing data and large assets out of files and commit messages. Authenticate through the provider. Confirm GitHub secret scanning and push protection.

```powershell
git diff --cached
.\.venv\Scripts\python.exe -B scripts/publication.py staged
# After committing
git log --stat HEAD --not --remotes=origin
.\.venv\Scripts\python.exe -B scripts/publication.py audit
```

The hooks check identities, paths, file sizes, content and secrets. The push hook also scans reachable history and restricts updates to a same-name branch on `origin`. Existing branches must fast-forward. Never bypass a failed or missing check. If a credential surfaces, stop publication, notify the owner privately, rotate or revoke it and recheck the affected history.
