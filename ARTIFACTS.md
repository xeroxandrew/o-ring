# Artifact index

[The public JSON Lines index](artifacts/manifest.jsonl) contains one record per verified experiment bundle. An empty index means there are no published bundle records. Public records contain an opaque artifact ID, experiment ID, release description, version, timestamp, byte count, source commit, availability and access class.

A private inventory beside each bundle stores file sizes, SHA-256 digests and the run configuration. Resolve the volume through authorized local settings. Never copy its name, private inventory, account details, service endpoints or signed links into Git. A public ID grants no access.

The original upstream dependency is [MuJoCo 4.2.0 for Linux x86-64](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0). It is fetched and integrity-checked on the cloud builder. Reference runs use no model weights or training data.

A fresh clone can read public metadata offline. Authorized researchers need their own authenticated cloud access to retrieve the underlying files. Large downloads always require explicit selection.
