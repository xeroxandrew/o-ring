"""Fail closed on unreviewed files, identity leaks or an unavailable scanner."""

from functools import lru_cache
import hashlib
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ALLOW = frozenset(Path("scripts/public-files.txt").read_text(encoding="utf-8").splitlines())
SCANNER = Path(".local/scanner/gitleaks.exe")
EXPECTED = "17157e2ee8b76fc8b1d8bee607a250e34b8a8023c8bc81822d4b5ee4d78fcb7c"
MAX_SIZE = 256 * 1024
SENSITIVE = re.compile(
    r"\b[A-Z]:[\\/]|/(?:home|Users)/[A-Za-z0-9._-]+|"
    r"\b[A-Z0-9._%+-]+@[A-Z0-9.-]+\.[A-Z]{2,}\b|"
    r"\b(?:ak|as|vo|ap|ta|st|se)-[A-Za-z0-9_-]{16,}\b|"
    r"\b(?:gh[pousr]_|github_pat_|hf_)[A-Za-z0-9_-]{15,}\b|"
    r"\b(?:sig|signature|x-amz-credential|x-amz-signature|access_token)=|"
    r"authorization\s*:\s*(?:basic|bearer)\s+|"
    r"(?:\.modal\.run\b|\.modal\.host\b|[a-z0-9]+\.internal\b)|"
    r"\$\s*\d|(?:USD|EUR)\s*\d|-----BEGIN (?:[A-Z]+ )?PRIVATE KEY",
    re.IGNORECASE,
)


def git(*args):
    return subprocess.run(["git", *args], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          check=True).stdout


def check_text(payload):
    if len(payload) > MAX_SIZE or b"\0" in payload:
        raise ValueError("oversized or binary file")
    text = payload.decode("utf-8")
    if SENSITIVE.search(text):
        raise ValueError("sensitive content")
    account = os.environ.get("USERNAME", "")
    if len(account) >= 4 and re.search(r"\b" + re.escape(account) + r"\b", text, re.I):
        raise ValueError("local account identifier")


def check_identity(name, email):
    if not re.fullmatch(r"[A-Za-z0-9-]{1,39}", name) or not re.fullmatch(
        r"(?:[0-9]+\+)?" + re.escape(name) + r"@users\.noreply\.github\.com", email, re.I
    ):
        raise ValueError("expected a GitHub no-reply identity")


@lru_cache(maxsize=None)
def inspect_blob(path, oid):
    if path not in ALLOW or int(git("cat-file", "-s", oid)) > MAX_SIZE:
        raise ValueError("path or size")
    payload = git("cat-file", "blob", oid)
    check_text(payload)
    if path == "artifacts/manifest.jsonl" and payload:
        sys.path.insert(0, str(Path.cwd()))
        from cloud.artifacts import read_manifest
        with tempfile.TemporaryDirectory() as work:
            target = Path(work) / "index"
            target.write_bytes(payload)
            read_manifest(target)


def inspect_tree(commit=None):
    records = git("ls-tree", "-rz", commit) if commit else git("ls-files", "--stage", "-z")
    for line in records.split(b"\0"):
        if not line:
            continue
        info, path = line.split(b"\t", 1)
        mode, second, third = info.decode("ascii").split()
        if mode not in ("100644", "100755") or (third != "0" if not commit else second != "blob"):
            raise ValueError("unsafe file type or unmerged entries")
        inspect_blob(path.decode("utf-8"), third if commit else second)


def scan(*args, payload=b""):
    # Use the bundled default rules. Reject silent overrides or inline exceptions.
    if any(k.startswith("GITLEAKS_CONFIG") for k in os.environ) or any(
        Path(p).exists() for p in (".gitleaksignore", ".gitleaks.toml")
    ):
        raise ValueError("scanner override")
    subprocess.run([str(SCANNER), *args, "--no-banner", "--redact", "--ignore-gitleaks-allow"],
                   input=payload, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)


def staged():
    with SCANNER.open("rb") as file:
        if hashlib.file_digest(file, "sha256").hexdigest() != EXPECTED:
            raise ValueError("unexpected scanner")
    for who in ("GIT_AUTHOR_IDENT", "GIT_COMMITTER_IDENT"):
        ident = git("var", who).decode().strip().split(" <")
        check_identity(ident[0], ident[1].split(">")[0])
    inspect_tree()
    git("diff", "--cached", "--check")
    scan("git", "--pre-commit", "--staged", ".")


def history(head):
    if not re.fullmatch(r"[0-9a-f]{40}", head):
        raise ValueError("invalid ref")
    commits = git("rev-list", head).decode().splitlines()
    if not commits:
        raise ValueError("empty history")
    for sha in commits:
        author, email, committer, address, message = git(
            "show", "-s", "--format=%an%x00%ae%x00%cn%x00%ce%x00%B", sha
        ).decode().split("\0", 4)
        check_identity(author, email)
        check_identity(committer, address)
        check_text(message.encode())
        scan("stdin", payload=message.encode())
        inspect_tree(sha)
    scan("git", "--log-opts=" + head, ".")
    print(f"Checked all {len(commits)} reachable commits.")


def review_push(line):
    ref, sha, remote, base = line.split()
    if ref != remote or not re.fullmatch(
        r"refs/heads/(?:main|(?:fix|feat|docs|test|refactor|perf|chore)/[a-z0-9]+(?:-[a-z0-9]+)*)", ref
    ):
        raise ValueError("expected a same-name branch")
    if sha == "0" * 40 or not re.fullmatch(r"[0-9a-f]{40}", sha):
        raise ValueError("expected a commit")
    if base != "0" * 40:
        git("merge-base", "--is-ancestor", base, sha)
    history(sha)


def main():
    mode = sys.argv[1]
    staged()
    if mode == "audit":
        history(git("rev-parse", "HEAD").decode().strip())
    elif mode == "outgoing":
        if sys.argv[2] != "origin" or sys.argv[3] != git("remote", "get-url", "origin").decode().strip():
            raise ValueError("unexpected destination")
        review_push(sys.stdin.read())
    elif mode != "staged":
        raise ValueError("unknown mode")
    print("Publication checks passed.")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Publication blocked ({type(exc).__name__}). Check allowlist, identity, "
              "Gitleaks and sensitive content privately.", file=sys.stderr)
        sys.exit(1)
