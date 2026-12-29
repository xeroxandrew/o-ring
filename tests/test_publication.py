import unittest

from scripts.publication import ALLOW, MAX_SIZE, check_identity, check_text


class PublicationTests(unittest.TestCase):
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
