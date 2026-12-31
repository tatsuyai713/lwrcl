import tempfile
from pathlib import Path
import unittest

from compare_variants import METRICS, comparison, summarize, wrapper


def trial(**changes):
    row = dict(run=1, mode="native", topology="ipc", payload="image", path="shm",
               scheduled=120, sent=120, received=120, missed=0, lost=0,
               missed_busy=0, missed_prepare=0, missed_wake=0, missed_unknown=0,
               late=0, duplicates=0, **{k: 1 for k in METRICS})
    return dict(row, **changes)


class CompareVariants(unittest.TestCase):
    def test_ratio_requires_accounting(self):
        before = summarize([trial()], 1)
        after = summarize([trial(**{k: 0.5 for k in METRICS})], 1)
        self.assertTrue(comparison(after, before)["all_half"])
        for k in METRICS:
            self.assertFalse(comparison(dict(after, **{k: 0.51}), before)["all_half"])
        self.assertFalse(comparison(dict(after, lost=1), before)["all_half"])
        self.assertFalse(comparison(dict(after, missed=1), before)["all_half"])

    def test_mismatch_rejected(self):
        for r in [trial(run=2), trial(received=119), trial(missed_wake=1), trial(duplicates=1)]:
            with self.assertRaises(ValueError):
                summarize([r], 1)

    def test_trial_medians_and_counts(self):
        result = summarize([trial(), trial(run=2, p50_us=7, received=119, lost=1),
                            trial(run=3, p50_us=2, received=119, sent=119, missed=1, missed_wake=1)], 3)
        self.assertEqual((2, 1, 1, 358), tuple(result[k] for k in ("p50_us", "lost", "missed", "received")))

    def test_runtime_selection(self):
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp) / "liblwrcl.so"
            runtime.touch()
            maps = Path(tmp) / "maps"
            maps.write_text(f"fast\t{runtime}\n")
            self.assertEqual(wrapper(maps, "fast", runtime.name, runtime), runtime.resolve())
            with self.assertRaises(ValueError):
                wrapper(maps, "fast", runtime.name, maps)

    def test_fixed_timing_has_no_ros_ratio(self):
        from compare_variants import main
        from unittest.mock import patch
        import csv

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for variant in ("before", "after"):
                (root / variant).mkdir()
                (root / variant / "liblwrcl_native.so").touch()
            args = ["compare_variants.py", "--mode", "native-loan", "--runs", "2",
                    "--output", str(root / "out.csv")]
            for variant in ("before", "after"):
                for part in ("bin", "lib"):
                    args += [f"--{variant}-{part}", str(root / variant)]
            order = []

            def fake_trial(mode, topology, payload, cpus, smoke, work, maps):
                import os
                path = Path(os.environ["NATIVE_LD"])
                order.append(path.name)
                maps.write_text(f"{mode}\t{path}/liblwrcl_native.so\n")
                row = trial()
                for key in ("run", "mode", "topology", "payload", "wrapper_bytes"):
                    del row[key]
                return row

            with patch("sys.argv", args), patch.dict("os.environ"), \
                    patch("compare_variants.bench.BIN", root), \
                    patch("compare_variants.bench.trial", fake_trial), \
                    patch("compare_variants.inspect", return_value=(100, 80, "")), \
                    patch("builtins.print"):
                main()
            self.assertEqual(order, ["before", "after", "after", "before"])
            with (root / "out.summary.csv").open() as f:
                row, = csv.DictReader(f)
            self.assertEqual(row["reference"], "before")
            self.assertEqual(row["wrapper_bytes_ratio"], "1.0")
