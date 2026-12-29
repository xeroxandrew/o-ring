import unittest
from unittest.mock import patch

from scripts.publication import ALLOW, MAX_SIZE, check_identity, check_text, review_push


class PublicationTests(unittest.TestCase):
    @patch("scripts.publication.history")
    @patch("scripts.publication.git")
    def test_review_branch(self, git, scan):
        branch = "refs/heads/fix/review-branches"
        sha, zero, old = "a"*40, "0"*40, "b"*40
        review_push(f"{branch} {sha} {branch} {zero}")
        git.assert_not_called()
        scan.assert_called_once_with(sha)
        review_push(f"{branch} {sha} {branch} {old}")
        git.assert_called_once_with("merge-base", "--is-ancestor", old, sha)
        git.side_effect = RuntimeError("non-fast-forward")
        with self.assertRaises(RuntimeError):
            review_push(f"{branch} {sha} {branch} {old}")
        self.assertEqual(scan.call_count, 2)

    def test_no_remap_deletion_tags_or_batch_push(self):
        branch, sha, zero = "refs/heads/main", "a"*40, "0"*40
        line = f"{branch} {sha} {branch} {zero}"
        for bad in (line.replace("main", "fix/topic", 1), line.replace(sha, zero),
                    line.replace("heads", "tags"), line + "\n" + line):
            with self.assertRaises(ValueError):
                review_push(bad)

    def test_private_or_binary(self):
        for item in (b"a" * (MAX_SIZE + 1), b"binary\0", b"user" + b"@example.test",
                     b"ak" + b"-" + b"x" * 22, b"vo" + b"-" + b"x" * 20,
                     b"Z" + b":\\" + b"example", b"cost $" + b"9", b"?sig" + b"=example"):
            with self.assertRaises(ValueError):
                check_text(item)
        check_text(b"MuJoCo 4.2.0")
        self.assertFalse(any(p.startswith((".private/", ".venv/", ".local/")) for p in ALLOW))

    def test_identity(self):
        check_identity("demo", "1+demo" + "@users.noreply.github.com")
        with self.assertRaises(ValueError):
            check_identity("demo", "owner" + "@example.test")
