#!/usr/bin/env python3
"""Measure the wrapper target alone, without cleaning any existing build tree."""
import argparse
import csv
import os
from pathlib import Path
import random
import subprocess
import tempfile
import time

SOURCE = Path(__file__).resolve().parents[2] / "lwrcl"
BACKENDS = {
    "native": ("native-libs", ""),
    "cyclonedds": ("cyclonedds-libs", "/opt/cyclonedds/lib/cmake"),
    "fastdds": ("fast-dds-libs", "/opt/fast-dds"),
    "zenoh": ("zenoh-libs", "/opt/zenoh/lib/cmake"),
    "adaptive-autosar": ("autosar-ap-libs", "/opt/autosar-ap/lib/cmake/AdaptiveAutosarAP;/opt/cyclonedds/lib/cmake"),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backends", choices=BACKENDS, nargs="+", default=list(BACKENDS))
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--compact", action="store_true",
                        help="Time the LWRCL_COMPACT_RELEASE build including link-time optimization")
    parser.add_argument("--output", default="build.csv")
    args = parser.parse_args()
    if min(args.jobs, args.runs) <= 0:
        parser.error("jobs and runs must be positive")
    with tempfile.TemporaryDirectory() as tmp, open(args.output, "x", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["run", "backend", "jobs", "seconds"])
        for backend in args.backends:
            folder, search = BACKENDS[backend]
            prefix = os.getenv(backend.upper().replace("-", "_") + "_LWRCL_PREFIX", "/opt/" + folder)
            extra = []
            if backend == "fastdds":
                extra = ["-Dfoonathan_memory_DIR=/opt/fast-dds/lib/foonathan_memory/cmake",
                         "-Dfastdds_DIR=/opt/fast-dds/share/fastdds/cmake",
                         "-Dfastcdr_DIR=/opt/fast-dds/lib/cmake/fastcdr",
                         "-Dtinyxml2_DIR=/opt/fast-dds/lib/cmake/tinyxml2"]
            subprocess.run(["cmake", "-S", SOURCE, *extra, "-B", Path(tmp) / backend,
                            "-DCMAKE_BUILD_TYPE=Release", "-DDDS_BACKEND=" + backend,
                            "-DLWRCL_COMPACT_RELEASE=" + ("ON" if args.compact else "OFF"),
                            "-DLWRCL_INSTALL_PREFIX=" + prefix, "-DCMAKE_PREFIX_PATH=" + search],
                           check=True)
        rng = random.Random(42)
        for run in range(1, args.runs + 1):
            rng.shuffle(args.backends)
            for backend in args.backends:
                cmd = ["cmake", "--build", Path(tmp) / backend, "--target"]
                subprocess.run(cmd + ["clean"], check=True)
                target = "lwrcl_native" if backend == "native" else "lwrcl"
                start = time.perf_counter()
                subprocess.run(cmd + [target, "--parallel", str(args.jobs)], check=True)
                writer.writerow([run, backend, args.jobs, round(time.perf_counter() - start, 3)])
                f.flush()


if __name__ == "__main__":
    main()
