# Artifact index

[The public JSON Lines index](artifacts/manifest.jsonl) contains one record per verified experiment bundle. An empty index means there are no published bundle records. Public records contain an opaque artifact ID, experiment ID, release description, version, timestamp, byte count, source commit, availability and access class.

A private inventory beside each bundle stores file sizes, SHA-256 digests and the run configuration. Resolve the volume through authorized local settings. Never copy its name, private inventory, account details, service endpoints or signed links into Git. A public ID grants no access.

The original upstream dependency is [MuJoCo 4.2.0 for Linux x86-64](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0). It is fetched and integrity-checked on the cloud builder. Reference runs use no model weights or training data.

A fresh clone can read public metadata offline. Authorized researchers need their own authenticated cloud access to retrieve the underlying files. Large downloads always require explicit selection.

## Inspect, verify and retrieve

Run from the repository root in PowerShell after [client setup](README.md). The following example selects the first verified run.

```powershell
$id = 'art_5aa23e8741abbd6d637fb20fa5ff5c1a'
.\.venv\Scripts\python.exe -B -m cloud.artifacts list
.\.venv\Scripts\python.exe -B -m cloud.artifacts inspect $id
.\.venv\Scripts\python.exe -B -m cloud.launch verify $id
.\.venv\Scripts\python.exe -B -m cloud.launch fetch $id report.html
```

The first two commands run offline. The others use a signed-in Modal profile and an existing private volume name in `.private/volume.txt`. A fresh checkout needs an authorized operator to provision this one-line file privately. The verification command streams the whole small reference bundle for digest checks without saving it. Retrieval verifies only the chosen member, compares public metadata, and writes to `.private/previews/<artifact_id>/`. It will not overwrite different content. Neither command starts a compute worker.

Available members are `report.html` (standalone replay), `summary.json` (SI metrics), `trajectory.csv` (one row per sample) and `ctest.log` (test results). The bundle limit is 16 MiB for this reference format. Future datasets and videos require separate opt-in handling. Do not run batch downloads on a desktop.

A worker with a trusted native filesystem can use `cloud.artifacts.resolve(root, artifact_id, filename)` to verify a bundle before access. On Modal, the launcher uses `read_remote` for a checked read from the provider. A run's private manifest records exact location, configuration, upstream digest, per-file sizes and SHA-256 values. Integrity depends on trusted access to that private manifest.

## Synchronize metadata

The launcher checks the persisted bundle before merging its public record. For a separate, already sanitized export, use `python -m cloud.artifacts merge <reviewed-record.json>`. The index rejects duplicate IDs with different metadata, extra fields, arbitrary descriptions and private storage locations. Inspect `git diff -- artifacts/manifest.jsonl` and the associated source revision. Stage only the reviewed index and intended documentation. Verify publication hooks, commit and push the reviewed changes to `main`. No cloud worker has GitHub publishing credentials.

A failed attempt can leave incomplete diagnostics on private storage. Treat them as unverified, keep them out of the public index and investigate before retrying.
