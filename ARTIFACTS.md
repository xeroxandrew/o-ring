# Artifacts

[Plate A with hook](https://github.com/xeroxandrew/o-ring/releases/download/station-v1/art_515ebbdd54ce3ba27ddfb5e441b042f1.mp4) · [Plate B with probe](https://github.com/xeroxandrew/o-ring/releases/download/station-v1/art_b4697521f1e350c7f02fff68346e26a6.mp4) · [All releases](https://github.com/xeroxandrew/o-ring/releases)

Station recordings live on GitHub Releases. Each MP4 is named for its artifact ID. The `video` field records its release tag, SHA-256 and byte count. The top-level size and access fields refer to the private measurements and report.

The [index](artifacts/manifest.jsonl) maps each verified run to a source commit and two opaque IDs, one for the experiment and one for its files. Anyone can inspect it offline.

```powershell
$id = 'art_b4697521f1e350c7f02fff68346e26a6'
.\.venv\Scripts\python.exe -B -m cloud.artifacts list
.\.venv\Scripts\python.exe -B -m cloud.artifacts inspect $id
```

## Open a private report

Use a [signed-in Modal client](docs/cloud.md) with access to the original workspace and environment. On a fresh clone, obtain the volume name privately from the operator and put it on one line in `.private/volume.txt`.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch verify $id
.\.venv\Scripts\python.exe -B -m cloud.launch fetch $id report.html
```

`verify` streams each file and checks its size and SHA-256 against the private inventory. `fetch` checks just the requested member and writes it to `.private/previews/<artifact_id>/`. Both check the public record. Neither starts a worker.

The sphere bundle contains `report.html`, `summary.json`, `trajectory.csv` and `ctest.log`. Station bundles add `preview.jpg` and `validation.csv`. The HTML player reads the published MP4 from GitHub. Use the download link if the browser cannot play the stream. The private reader caps a bundle at 16 MiB.

## Register a run

The worker writes measurements and a private inventory with exact paths, hashes and configuration. On a trusted native filesystem, `cloud.artifacts.resolve(root, artifact_id, filename)` verifies a bundle before use. The launcher reads the persisted files back through `read_remote` before updating the index. Leave incomplete runs private.

Use `python -m cloud.artifacts merge <reviewed-record.json>` to import a sanitized record separately. Check `git diff -- artifacts/manifest.jsonl` against the run's source revision and follow the [publication checks](CONTRIBUTING.md). No private paths, signed links, logs or credentials belong in Git.
