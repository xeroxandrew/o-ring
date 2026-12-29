# Artifacts

The [index](artifacts/manifest.jsonl) maps each verified run to a source commit and two opaque IDs, one for the experiment and one for its files. Anyone can inspect it offline.

```powershell
$id = 'art_5aa23e8741abbd6d637fb20fa5ff5c1a'
.\.venv\Scripts\python.exe -B -m cloud.artifacts list
.\.venv\Scripts\python.exe -B -m cloud.artifacts inspect $id
```

## Open a replay

Use a [signed-in Modal client](docs/cloud.md) with access to the original workspace and environment. On a fresh clone, obtain the volume name privately from the operator and put it on one line in `.private/volume.txt`.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch verify $id
.\.venv\Scripts\python.exe -B -m cloud.launch fetch $id report.html
```

`verify` streams each file and checks its size and SHA-256 against the private inventory. `fetch` checks just the requested member and writes it to `.private/previews/<artifact_id>/`. Both check the public record. Neither starts a worker.

The sphere bundle contains `report.html`, `summary.json`, `trajectory.csv` and `ctest.log`. The reference reader caps a bundle at 16 MiB. Keep large recordings and datasets in cloud storage.

## Register a run

The worker writes measurements and a private inventory with exact paths, hashes and configuration. On a trusted native filesystem, `cloud.artifacts.resolve(root, artifact_id, filename)` verifies a bundle before use. The launcher reads the persisted files back through `read_remote` before updating the index. Leave incomplete runs private.

Use `python -m cloud.artifacts merge <reviewed-record.json>` to import a sanitized record separately. Check `git diff -- artifacts/manifest.jsonl` against the run's source revision and follow the [publication checks](CONTRIBUTING.md). No private paths, signed links, logs or credentials belong in Git.
