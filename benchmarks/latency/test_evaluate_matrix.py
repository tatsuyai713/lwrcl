from itertools import product
import tempfile
import unittest

from evaluate_matrix import CASES, FIXED_BASE, NORMAL_BASE, ROS, prefixes, schedule


class MatrixTest(unittest.TestCase):
    def test_only_matching_backends_have_ratios(self):
        from unittest.mock import patch
        from evaluate_matrix import ratios
        with patch("evaluate_matrix.wrapper"), patch("evaluate_matrix.inspect", return_value=(1, 1)), \
                patch("evaluate_matrix.summarize", return_value={}), patch("evaluate_matrix.comparison", return_value={}):
            rows = list(ratios([], None, 3))
        pairs = [("cyclone", "ros-c"), ("fast", "ros-f"), ("zenoh", "ros-z")]
        self.assertCountEqual([(r["mode"], r["reference"], r["topology"], r["payload"]) for r in rows],
                              [(m, ref, *case.split("-")) for m, ref in pairs for case in CASES])

    def test_normal_schedule(self):
        jobs = list(schedule(3, False))
        expected = [(run, mode, *case.split("-"))
                    for run, mode, case in product(range(1, 4), NORMAL_BASE, CASES)]
        self.assertCountEqual(jobs, expected)
        self.assertEqual(jobs, list(schedule(3, False)))
        for mode, (ref,) in ROS.items():
            for case in CASES:
                directions = []
                for run in range(1, 4):
                    pos = jobs.index((run, mode, *case.split("-")))
                    directions.append(pos - jobs.index((run, ref, *case.split("-"))))
                self.assertEqual(abs(directions[0]), 1)
                self.assertEqual(directions[1], -directions[0])
                self.assertEqual(directions[2], directions[0])

    def test_fixed_schedule(self):
        self.assertCountEqual(schedule(3, True), [
            (run, mode, "ipc", "image") for run, mode in product(range(1, 4), FIXED_BASE)
        ])

    def test_prefixes(self):
        with tempfile.TemporaryDirectory() as tmp:
            native, cyclone = [f"{key}={tmp}:{tmp}" for key in ("native", "cyclone")]
            self.assertEqual(set(prefixes([native, cyclone], FIXED_BASE)), {"native", "cyclone"})
            for specs in ([native], [native, cyclone, native], [cyclone, f"native={tmp}"],
                          [native, cyclone, f"unknown={tmp}"], [native, cyclone, f"ros-c={tmp}:"]):
                with self.assertRaises(ValueError):
                    prefixes(specs, FIXED_BASE)
