"""Run paired Native delivery trials against two isolated installations."""
import argparse
import csv
import os
from pathlib import Path
import random
import tempfile

import profile_native as profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for variant in ("before", "after"):
        parser.add_argument(f"--{variant}-bin", required=True, type=Path)
        parser.add_argument(f"--{variant}-lib", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check-interop", action="store_true",
                        help="Check mixed-version IPC in both directions before timing")
    parser.add_argument("--runs", type=int, default=5, help="Use 0 with --check-interop for checks only")
    args = parser.parse_args()
    if args.runs < 0 or (not args.runs and not args.check_interop):
        parser.error("Expected a positive run count or --check-interop")
    if args.runs and not args.output:
        parser.error("Timed trials require --output")
    jobs = [("native", topology, payload) for topology in ("local", "ipc")
            for payload in ("string", "image")]
    jobs.extend((mode, "ipc", "image") for mode in ("native-fixed", "native-loan"))
    rng = random.Random(42)
    cpus = os.getenv("BENCH_CPUS", "0-15")
    if args.check_interop:
        for tx, rx in (("before", "after"), ("after", "before")):
            profile.BIN = getattr(args, tx + "_bin").resolve()
            os.environ["NATIVE_LD"] = str(getattr(args, tx + "_lib").resolve())
            receiver = (getattr(args, rx + "_bin").resolve(), getattr(args, rx + "_lib").resolve())
            for mode, topology, payload in jobs:
                if topology != "ipc":
                    continue
                with tempfile.TemporaryDirectory(prefix="lat-", dir="/tmp") as tmp:
                    metrics = profile.trial(mode, topology, payload, cpus, True, Path(tmp),
                                            Path(tmp) / "maps", native_rx=receiver)
                print(tx, "->", rx, mode, payload, metrics["sent"], metrics["received"], flush=True)
                if metrics["lost"] or metrics["duplicates"]:
                    raise RuntimeError("Mixed-version delivery failed")
    if not args.runs:
        return
    with args.output.open("x", newline="") as output:
        writer = None
        for run in range(1, args.runs + 1):
            order = list(enumerate(jobs))
            rng.shuffle(order)
            for index, (mode, topology, payload) in order:
                variants = ("before", "after")
                if (index + run) % 2 == 0:
                    variants = variants[::-1]
                for variant in variants:
                    print(run, variant, mode, topology, payload, flush=True)
                    profile.BIN = getattr(args, variant + "_bin").resolve()
                    os.environ["NATIVE_LD"] = str(getattr(args, variant + "_lib").resolve())
                    with tempfile.TemporaryDirectory(prefix="lat-", dir="/tmp") as tmp:
                        metrics = profile.trial(mode, topology, payload, cpus, False, Path(tmp),
                                                Path(tmp) / "maps")
                    row = dict(run=run, variant=variant, mode=mode, topology=topology,
                               payload=payload, **metrics)
                    if writer is None:
                        writer = csv.DictWriter(output, fieldnames=list(row), lineterminator="\n")
                        writer.writeheader()
                    writer.writerow(row)
                    output.flush()
                    if metrics["duplicates"]:
                        raise RuntimeError("Duplicate delivery")


if __name__ == "__main__":
    main()
