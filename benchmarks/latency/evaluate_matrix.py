#!/usr/bin/env python3
"""Interleave LWRCL and ROS 2 trials and generate footprint and ratio reports.

Source the ROS 2 environment and set BENCH_CPUS to the desired CPU list.
Supply --prefix MODE=BIN:LIB[:DEPENDENCY...] for native, cyclone, fast,
zenoh and autosar and --prefix MODE=BIN for ros-c, ros-f and ros-z.
All three ROS modes must use the same delivery_ros2 executable.
Use --fixed in a separate invocation with at least native and cyclone
prefixes to add fixed-size IPC results in the same output directory.
Fixed-size trials include buffer preparation and have no ROS ratio.
"""
import argparse
import csv
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile

from compare_variants import BACKENDS, CASES, ROS, comparison, summarize, wrapper
from footprint import inspect
import profile_native as bench
from report import aggregate

HERE = Path(__file__).resolve().parent
FIXED_BASE = {"fixed-c": "cyclone", "native-fixed": "native", "native-loan": "native"}
NORMAL_BASE = {m: m for m in (*BACKENDS, *bench.RMW)}
DAEMON = ("daemon_cpu_pct", "daemon_rss_kib", "daemon_vmsize_kib", "daemon_pss_kib")


def prefixes(recipes, base):
    installs = {}
    for recipe in recipes:
        key, _, value = recipe.partition("=")
        parts = value.split(os.pathsep)
        if (key not in NORMAL_BASE or key in installs or not all(parts)
                or (len(parts) == 1) != (key in bench.RMW)):
            raise ValueError(f"Invalid or repeated --prefix {recipe}")
        paths = tuple(Path(part).resolve(strict=True) for part in parts)
        if not all(path.is_dir() for path in paths):
            raise ValueError(f"Expected directories for {recipe}")
        installs[key] = paths
    missing = set(base.values()) - installs.keys()
    if missing:
        raise ValueError("Missing --prefix for " + ", ".join(sorted(missing)))
    return installs


def configure(directory, installs, base):
    bench.BIN = directory
    for mode, key in base.items():
        paths = installs[key]
        name = "delivery_" + (bench.FIXED | bench.MODES)[mode]
        exe = paths[0] / name
        if not exe.is_file() or not os.access(exe, os.X_OK):
            raise ValueError(f"Missing executable {exe}")
        link = directory / name
        if not link.exists():
            link.symlink_to(exe)
        elif not link.samefile(exe):
            raise ValueError(f"Conflicting prefixes for {name}")
        if key in BACKENDS:
            os.environ[BACKENDS[key]] = os.pathsep.join(map(str, paths[1:]))


def schedule(runs, fixed):
    rng = random.Random(42)
    for run in range(1, runs + 1):
        if fixed:
            modes = list(bench.FIXED)
            rng.shuffle(modes)
            for mode in modes:
                yield run, mode, "ipc", "image"
            continue
        cases = list(enumerate(CASES))
        rng.shuffle(cases)
        for index, case in cases:
            topology, payload = case.split("-")
            groups = [(mode, *refs) for mode, refs in ROS.items()]
            groups.extend([("native",), ("autosar",)])
            order = list(enumerate(groups))
            rng.shuffle(order)
            for position, group in order:
                if (run + index + position) % 2 == 0:
                    group = group[::-1]
                for mode in group:
                    yield run, mode, topology, payload


def soname(key):
    if key in bench.RMW:
        return "librclcpp.so"
    return "liblwrcl_native.so" if key == "native" else "liblwrcl.so"


def measure(args, base, installs, output, maps):
    with output.open("x", newline="") as raw, maps.open("x") as manifest:
        writer = None
        for run, mode, topology, payload in schedule(args.runs, args.fixed):
            print(run, mode, topology, payload, flush=True)
            key = base[mode]
            with tempfile.TemporaryDirectory(prefix="lat-") as tmp:
                directory = Path(tmp)
                paths = directory / "maps"
                metrics = bench.trial(mode, topology, payload, args.cpus, False, directory, paths)
                expected = None if key in bench.RMW else installs[key][1] / soname(key)
                wrapper(paths, mode, soname(key), expected)
                manifest.write(paths.read_text())
                manifest.flush()
            row = dict(run=run, mode=mode, topology=topology, payload=payload, **metrics)
            if writer is None:
                fields = list(row)
                if not args.fixed:
                    fields.extend(k for k in DAEMON if k not in row)
                writer = csv.DictWriter(raw, fieldnames=fields, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            raw.flush()
            if int(row["duplicates"]):
                raise ValueError("Duplicate delivery")


def ratios(rows, maps, runs):
    results = {}
    for mode in NORMAL_BASE:
        size = inspect(wrapper(maps, mode, soname(mode)))[1]
        for case in CASES:
            topology, payload = case.split("-")
            key = mode, topology, payload
            group = [dict(row, wrapper_bytes=size) for row in rows
                     if (row["mode"], row["topology"], row["payload"]) == key]
            results[key] = summarize(group, runs)
    for (mode, topology, payload), value in results.items():
        for ref in ROS.get(mode, ()):
            reference = results[ref, topology, payload]
            yield dict(mode=mode, topology=topology, payload=payload, reference=ref, **value,
                       **{"ref_" + k: v for k, v in reference.items()}, **comparison(value, reference))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--prefix", action="append", required=True, metavar="MODE=BIN[:LIB...]")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cpus", default=os.getenv("BENCH_CPUS"), help="CPU list for taskset")
    parser.add_argument("--fixed", action="store_true")
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    base = FIXED_BASE if args.fixed else NORMAL_BASE
    try:
        installs = prefixes(args.prefix, base)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    raw = out / ("fixed.csv" if args.fixed else "delivery.csv")
    maps = raw.with_suffix(".csv.maps")
    footprint = out / ("fixed-files.csv" if args.fixed else "footprint.csv")
    summary = out / ("fixed.md" if args.fixed else "summary.md")
    files = [raw, maps, footprint, summary]
    if not args.fixed:
        files.append(out / "ratios.csv")
    for path in files:
        if path.exists():
            parser.error(f"Output already exists: {path}")
    with tempfile.TemporaryDirectory(prefix="delivery-") as tmp:
        configure(Path(tmp), installs, base)
        measure(args, base, installs, raw, maps)
        with raw.open() as stream:
            rows = list(csv.DictReader(stream))
        aggregate(rows, args.runs, fixed=args.fixed)
        subprocess.run([sys.executable, HERE / "footprint.py", maps, "--output", footprint],
                       env=dict(os.environ, BIN_DIR=tmp), check=True)
    command = [sys.executable, HERE / "report.py", out, "--runs", str(args.runs)]
    if args.fixed:
        command.append("--fixed-ipc")
    with summary.open("x") as stream:
        subprocess.run(command, stdout=stream, check=True)
    if not args.fixed:
        comparisons = list(ratios(rows, maps, args.runs))
        with (out / "ratios.csv").open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(comparisons[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(comparisons)


if __name__ == "__main__":
    main()
