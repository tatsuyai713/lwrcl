#!/usr/bin/env python3
"""Rotate two LWRCL builds and matching ROS 2 RMWs over four workloads.

For each selected mode supply --before MODE=BIN:LIB[:DEPENDENCY...],
--after MODE=BIN:LIB[:DEPENDENCY...] and --ros ROS_MODE=BIN. ROS_MODE
is ros-c for cyclone, ros-f for fast and ros-z for zenoh. Source the
ROS 2 environment and set BENCH_CPUS or --cpus before running.

trials.csv preserves all observations in order. delivery.csv contains
the new build and ROS 2. before.csv contains the previous build. The
ratios compare the new build with the previous one and the same RMW.
Combined CPU and PSS include the external router where applicable.
Use --cases local-image for a targeted rerun. A subset of cases emits
only trials.csv, ratios.csv and library manifests.
"""
import argparse
import csv
from itertools import product
import os
from pathlib import Path
import random
from statistics import median
import subprocess
import sys
import tempfile

from compare_variants import BACKENDS, CASES, ROS, comparison, summarize, wrapper
from evaluate_matrix import DAEMON, HERE, prefixes, soname
from footprint import inspect
import profile_native as bench

VERSIONS = ("before", "after", "ros")


def schedule(modes, runs, cases=CASES):
    """Balance trial positions in blocks of three runs per workload."""
    rng = random.Random(42)
    cells = [(m, *case.split("-")) for m, case in product(modes, cases)]
    orders = {}
    for cell in cells:
        order = list(VERSIONS)
        rng.shuffle(order)
        orders[cell] = order
    for run in range(runs):
        rng.shuffle(cells)
        for cell in cells:
            mode, topology, payload = cell
            order = orders[cell]
            offset = run % len(order)
            for version in order[offset:] + order[:offset]:
                key = ROS[mode][0] if version == "ros" else mode
                yield run + 1, version, key, topology, payload


def installations(args):
    modes = {mode: mode for mode in args.modes}
    refs = {mode: ROS[mode][0] for mode in modes}
    installs = {}
    for version in VERSIONS:
        required = refs if version == "ros" else modes
        dirs = prefixes(getattr(args, version), required)
        if set(dirs) != set(required.values()):
            raise ValueError(f"Unexpected --{version} prefix")
        for mode, paths in dirs.items():
            binary = paths[0] / ("delivery_" + bench.MODES[mode])
            if not binary.is_file() or not os.access(binary, os.X_OK):
                raise ValueError(f"Missing executable {binary}")
            if version != "ros" and not (paths[1] / soname(mode)).is_file():
                raise ValueError(f"Missing {soname(mode)} under {paths[1]}")
            installs[version, mode] = paths
    if len({(paths[0] / "delivery_ros2").resolve() for (v, _), paths in installs.items() if v == "ros"}) != 1:
        raise ValueError("Use the same ROS 2 executable for all RMWs")
    return installs


def measure(args, installs):
    with (args.output / "trials.csv").open("x", newline="") as stream:
        writer = None
        for run, version, mode, topology, payload in schedule(args.modes, args.runs, args.cases):
            print(run, version, mode, topology, payload, flush=True)
            paths = installs[version, mode]
            bench.BIN = paths[0]
            expected = None
            if version != "ros":
                os.environ[BACKENDS[mode]] = os.pathsep.join(map(str, paths[1:]))
                expected = paths[1] / soname(mode)
            with tempfile.TemporaryDirectory(prefix="lat-") as tmp:
                directory = Path(tmp)
                maps = directory / "maps"
                result = bench.trial(mode, topology, payload, args.cpus, False, directory, maps)
                path = wrapper(maps, mode, soname(mode), expected)
                manifest = "before.csv.maps" if version == "before" else "delivery.csv.maps"
                with (args.output / manifest).open("a") as target:
                    target.write(maps.read_text())
            row = dict(run=run, version=version, mode=mode, topology=topology,
                       payload=payload, wrapper_bytes=inspect(path)[1], **result)
            if writer is None:
                fields = list(row) + [k for k in DAEMON if k not in row]
                writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            stream.flush()


def comparisons(rows, modes, runs, cases=CASES):
    data = {}
    for version in VERSIONS:
        group = [r for r in rows if r["version"] == version]
        for mode, case in product(modes, cases):
            actual = ROS[mode][0] if version == "ros" else mode
            key = (actual, *case.split("-"))
            chunk = [r for r in group if (r["mode"], r["topology"], r["payload"]) == key]
            values = summarize(chunk, runs)
            for metric in ("cpu_pct", "pss_kib"):
                combined = values[metric]
                if actual in ("zenoh", "ros-z"):
                    combined = median(float(r[metric]) + float(r["daemon_" + metric]) for r in chunk)
                values["combined_" + metric] = combined
            data[(version, *key)] = values
    for mode, case in product(modes, cases):
        topology, payload = case.split("-")
        value = data["after", mode, topology, payload]
        for version, ref in (("before", mode), ("ros", ROS[mode][0])):
            base = data[version, ref, topology, payload]
            label = "before" if version == "before" else ref
            yield dict(mode=mode, topology=topology, payload=payload, reference=label, **value,
                       **{"ref_" + k: v for k, v in base.items()}, **comparison(value, base))


def save(path, rows):
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def report(args, installs):
    out = args.output
    with (out / "trials.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    actual = [(int(r["run"]), r["version"], r["mode"], r["topology"], r["payload"]) for r in rows]
    if actual != list(schedule(args.modes, args.runs, args.cases)):
        raise ValueError("Unexpected trial order or missing trials")
    save(out / "ratios.csv", list(comparisons(rows, args.modes, args.runs, args.cases)))
    if set(args.cases) != set(CASES):
        return
    for name in ("before", "delivery"):
        before = name == "before"
        group = [{k: v for k, v in r.items() if k not in ("version", "wrapper_bytes")}
                 for r in rows if (r["version"] == "before") == before]
        save(out / (name + ".csv"), group)
        maps = out / (name + ".csv.maps")
        footprint = out / ("before-files.csv" if before else "footprint.csv")
        with tempfile.TemporaryDirectory() as tmp:
            for (version, mode), paths in installs.items():
                if (version == "before") == before:
                    binary = paths[0] / ("delivery_" + bench.MODES[mode])
                    link = Path(tmp) / binary.name
                    if not link.exists():
                        link.symlink_to(binary)
            subprocess.run([sys.executable, HERE / "footprint.py", maps, "--output", footprint],
                           env=dict(os.environ, BIN_DIR=tmp), check=True)
    with (out / "summary.md").open("x") as stream:
        subprocess.run([sys.executable, HERE / "report.py", out, "--runs", str(args.runs)],
                       stdout=stream, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--modes", nargs="+", choices=ROS, required=True)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--cpus", default=os.getenv("BENCH_CPUS"))
    for version in VERSIONS:
        parser.add_argument("--" + version, action="append", required=True, metavar="MODE=BIN[:LIB...]")
    args = parser.parse_args()
    if len(set(args.cases)) != len(args.cases):
        parser.error("Repeated case")
    if args.runs < 1 or len(set(args.modes)) != len(args.modes):
        parser.error("Use positive runs and distinct modes")
    try:
        installs = installations(args)
        args.output.mkdir(parents=True)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    measure(args, installs)
    report(args, installs)


if __name__ == "__main__":
    main()
