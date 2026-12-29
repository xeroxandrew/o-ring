from datetime import UTC, datetime, timedelta
from decimal import Decimal
import unittest
from unittest.mock import patch

from cloud import launch


class LaunchTests(unittest.TestCase):
    def setUp(self):
        # Arbitrary unitless values for testing accounting invariants.
        self.cfg = dict(cpu_second=1, gib_second=1, overhead_reserve=50,
                        per_run_reserve=5000, max_runs=4, allocation=10000,
                        workspace_limit=14000, verified_credit=15000, cycle_baseline=0,
                        lifetime_limit=18000, overage_checks_passed=True,
                        approved_until_utc=(datetime.now(UTC) + timedelta(hours=1)).isoformat())

    def test_estimate_and_reservations(self):
        self.assertEqual(launch.estimate(self.cfg), (1200, 4270))
        self.assertEqual(launch.check(self.cfg, [], 0, 0), 5000)
        rows = [{"event": "reserve", "amount": 5000}, {"event": "failed"}]
        self.assertEqual(launch.check(self.cfg, rows, 1, 0), 5000)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, rows * 2, 0, 0)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, [], Decimal("5000.01"), 0)

    def test_fail_closed(self):
        for change in (dict(overage_checks_passed=False), dict(max_runs=0),
                       dict(approved_until_utc="2020-01-01T00:00:00+00:00"),
                       dict(verified_credit=2), dict(per_run_reserve=1), dict(gib_second="NaN"),
                       dict(lifetime_limit=1000), dict(workspace_limit=99999), dict(cycle_baseline=1)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.check({**self.cfg, **change}, [], 0, 0)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, [], 0, 1)

    def test_no_unindexed_download(self):
        with patch.object(launch.artifacts, "read_manifest", return_value={}), \
             patch.object(launch.artifacts, "read_remote") as remote:
            with self.assertRaises(launch.Blocked):
                launch.retrieve("unknown", "report.html")
            remote.assert_not_called()
