import unittest
from unittest.mock import patch

from profile_native import WORKLOAD, environment, summarize
from report import aggregate


class DeploymentSettings(unittest.TestCase):
    @patch.dict("os.environ", {"ZENOH_ROUTER": "custom", "ZENOH_CONFIG_OVERRIDE": "custom",
                               "ARA_COM_EVENT_BINDING": "auto"})
    def test_zenoh_sessions_and_autosar_binding(self):
        local, ros = environment("zenoh"), environment("ros-z")
        self.assertEqual(local["ZENOH_SESSION_CONFIG_URI"], ros["ZENOH_SESSION_CONFIG_URI"])
        for env in (local, ros):
            self.assertNotIn("ZENOH_ROUTER", env)
            self.assertNotIn("ZENOH_CONFIG_OVERRIDE", env)
        self.assertEqual(ros["RMW_IMPLEMENTATION"], "rmw_zenoh_cpp")
        self.assertEqual(environment("autosar")["ARA_COM_EVENT_BINDING"], "iceoryx")


class DeliveryMetrics(unittest.TestCase):
    def test_loss_skips_and_deadlines_are_distinct(self):
        # Five measured slots. Skip #2, lose #4, deliver #3 after its deadline.
        events = [(0, 0, "tx"), (0, 1, "uds"),
                  (1, 1000100, "tx"), (3, 3000200, "tx"), (4, 4000000, "tx"),
                  (5, 5000000, "tx"), (1, 1001100, "uds"), (1, 1001200, "uds"),
                  (5, 5003000, "uds"), (3, 5004000, "uds")]
        row = summarize(events, 1, 6, 0, 1000, "uds")
        self.assertEqual((row["scheduled"], row["sent"], row["received"]), (5, 4, 3))
        self.assertEqual((row["missed"], row["lost"], row["late"], row["duplicates"]), (1, 1, 1, 1))
        self.assertEqual(row["delivered_hz"], 600)
        self.assertEqual(row["p50_us"], 3)
        self.assertEqual(row["p99_us"], 2003.8)

    def test_rejects_mismatched_path_or_invalid_timestamps(self):
        for events in ([], [(0, 1, "shm")], [(0, 2, "tx"), (0, 1, "shm")],
                       [(0, 1, "tx"), (0, 2, "local")], [(1, 1, "tx"), (1, 2, "shm")],
                       [(0, 1, "tx"), (0, 2, "tx"), (0, 3, "shm")]):
            with self.subTest(events=events), self.assertRaises(ValueError):
                summarize(events, 0, 1, 0, 1000, "shm")


class BalancedReport(unittest.TestCase):
    def test_all_conditions_required(self):
        rows = [dict(run=i, mode="example", path="middleware", topology=topology,
                     payload=payload, scheduled=4*hz, sent=4*hz, received=4*hz-1,
                     lost=1, late=0, missed=0, duplicates=0, min_us=1, p50_us=value,
                     p90_us=value, p99_us=value, cpu_pct=2, delivered_hz=hz-0.25,
                     rss_kib=10, pss_kib=8, vmsize_kib=15)
                for topology in ("local", "ipc") for payload, (hz, _) in WORKLOAD.items()
                for i, value in enumerate([2, 1, 90], start=1)]
        local = [r for r in rows if r["topology"] == "local" and r["payload"] == "string"]
        self.assertEqual(len(aggregate(local, 3, local_string=True)), 1)
        for wrong in (rows, local[:-1], local + local[:1]):
            with self.assertRaises(ValueError):
                aggregate(wrong, 3, local_string=True)
        ipc = [r for r in rows if r["topology"] == "ipc"]
        self.assertEqual(len(aggregate(ipc, 3, ipc_only=True)), 2)
        for wrong in (rows, ipc[:-1], ipc + ipc[:1], ipc[:3]):
            with self.assertRaises(ValueError):
                aggregate(wrong, 3, ipc_only=True)
        result = aggregate(rows, 3)["example", "ipc", "image"]
        self.assertEqual((result["p50_us"], result["high"], result["lost"]), (2, 90, 3))
        daemon_rows = [dict(t, mode="zenoh", daemon_cpu_pct=1, daemon_pss_kib=3,
                            daemon_rss_kib=5, daemon_vmsize_kib=20) for t in rows]
        total = aggregate(daemon_rows, 3)["zenoh", "ipc", "image"]
        self.assertEqual((total["combined_cpu_pct"], total["combined_pss_kib"]), (3, 11))
        for bad in (rows[:-1], rows[:-3], rows + rows[:1], [dict(rows[0], lost=2)] + rows[1:]):
            with self.assertRaises(ValueError):
                aggregate(bad, 3)


if __name__ == "__main__":
    unittest.main()
