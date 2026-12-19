"""Compare the five installed LWRCL profiles with Fast DDS and a local String."""
import argparse
import csv
import os
from pathlib import Path
import random
import tempfile

import profile_native as bench
from report import aggregate


def measure(prefix, cpus):
    bench.BIN = prefix / "bin"
    os.environ["FASTDDS_LD"] = str(prefix / "lib")
    with tempfile.TemporaryDirectory(prefix="lat-", dir="/tmp") as tmp:
        maps = Path(tmp) / "maps"
        result = bench.trial("fast", "local", "string", cpus, False, Path(tmp), maps)
        wrappers = [Path(line.split("\t")[1]) for line in maps.read_text().splitlines()
                    if line.endswith("/liblwrcl.so")]
        if wrappers != [(prefix / "lib/liblwrcl.so").resolve(strict=True)]:
            raise RuntimeError(f"Unexpected runtime for {prefix}: {wrappers}")
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Parent of the five profile install prefixes")
    parser.add_argument("--output", type=Path, default=Path("profiles.csv"))
    parser.add_argument("--runs", type=int, default=5)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    profiles = ["light", "basic", "standard", "extended", "all"]
    root = args.root.resolve()
    for name in profiles:
        prefix = root / name
        header = (prefix / "include/lwrcl_profile.hpp").read_text()
        if f'#define LWRCL_PROFILE_NAME "{name}"' not in header:
            parser.error(f"Profile mismatch in {prefix}")
        if not (prefix / "bin/delivery_fastdds_normal").is_file():
            parser.error(f"Build the Fast DDS benchmark in {prefix}/bin first")
    rng = random.Random(42)
    cpus = os.getenv("BENCH_CPUS", "0-15")
    with args.output.open("x", newline="") as output:
        writer = None
        for run in range(1, args.runs + 1):
            rng.shuffle(profiles)
            for name in profiles:
                print(run, name, flush=True)
                metrics = measure(root / name, cpus)
                row = dict(run=run, mode=name, topology="local", payload="string", **metrics)
                if writer is None:
                    writer = csv.DictWriter(output, fieldnames=list(row), lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)
                output.flush()
    with args.output.open() as trials:
        aggregate(csv.DictReader(trials), args.runs, local_string=True)


if __name__ == "__main__":
    main()
