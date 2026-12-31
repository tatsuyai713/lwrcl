#!/usr/bin/env python3
"""Pair two installed wrappers, verify the mapped libraries and compare to Jazzy.

For normal workloads pass --ros-csv from profile_native.py with the same
conditions, plus its adjacent .maps file. Fixed-size benchmarks have a
different timing boundary and no corresponding ROS 2 binary.

Output contains paired raw trials and an adjacent .summary.csv with one
row per workload and reference. Ratios are after/reference (lower is
better). The size is the stripped wrapper only. CPU and PSS are for both
endpoints together, excluding daemons as in profile_native.py. Native and
AUTOSAR have no equivalent RMW here, so only their before/after results are shown.
For the half target require all five ratios <= 0.5 and no misses or loss.
Use the same BENCH_CPUS, ROS_DOMAIN_ID and host for all trials.
"""
import argparse
import csv
import os
from pathlib import Path
import random
from statistics import median
import tempfile

from footprint import inspect
import profile_native as bench

BACKENDS = {"native": "NATIVE_LD", "cyclone": "CYCLONEDDS_LD", "fast": "FASTDDS_LD",
            "zenoh": "ZENOH_LD", "autosar": "AUTOSAR_LD"}
ROS = {"cyclone": ("ros-c",), "fast": ("ros-f",), "zenoh": ("ros-z",)}
CASES = ("local-string", "ipc-string", "local-image", "ipc-image")
METRICS = ("p50_us", "p99_us", "cpu_pct", "pss_kib", "wrapper_bytes")


def wrapper(maps, mode, filename, expected=None):
    paths = set()
    for line in maps.read_text().splitlines():
        key, name = line.split("\t", 1)
        path = Path(name)
        if key == mode and (path.name == filename or path.name.startswith(filename + ".")):
            paths.add(path.resolve(strict=True))
    if len(paths) != 1 or (expected and expected.resolve(strict=True) not in paths):
        raise ValueError(f"Unexpected {filename} mappings for {mode}: {paths}")
    return paths.pop()


def summarize(rows, runs):
    if not runs or sorted(int(r["run"]) for r in rows) != list(range(1, runs + 1)):
        raise ValueError("Missing or duplicate trials")
    if len({(r["mode"], r["topology"], r["payload"], r["path"]) for r in rows}) != 1:
        raise ValueError("Inconsistent workload or path")
    for r in rows:
        if (int(r["scheduled"]) != 4 * bench.WORKLOAD[r["payload"]][0] or
                int(r["scheduled"]) != int(r["sent"]) + int(r["missed"]) or
                int(r["sent"]) != int(r["received"]) + int(r["lost"]) or
                any(int(r[k]) < 0 for k in ("missed", "late", "lost")) or
                int(r["duplicates"]) or not int(r["received"])):
            raise ValueError("Invalid delivery counts")
        if sum(int(r[k]) for k in (*bench.MISS_PHASES, "missed_unknown")) != int(r["missed"]):
            raise ValueError("Invalid missed-slot accounting")
    if len({r["wrapper_bytes"] for r in rows}) != 1:
        raise ValueError("Wrapper size changed during measurement")
    result = {k: median(float(r[k]) for r in rows) for k in METRICS}
    result.update({k: sum(int(r[k]) for r in rows) for k in ("received", "missed", "lost", "late")})
    return result


def reference(path, modes, cases):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    maps = Path(str(path) + ".maps")
    refs = {}
    for mode in modes:
        size = inspect(wrapper(maps, mode, "librclcpp.so"))[1]
        runs = len({r["run"] for r in rows if r["mode"] == mode})
        for case in cases:
            group = [dict(r, wrapper_bytes=size) for r in rows if r["mode"] == mode
                     and (r["topology"], r["payload"]) == case]
            refs[mode, case] = summarize(group, runs)
    return refs


def measure(args, cases, backend):
    filename = "liblwrcl_native.so" if backend == "native" else "liblwrcl.so"
    installs = {}
    for version in ("before", "after"):
        directory = getattr(args, version + "_bin").resolve(strict=True)
        library = getattr(args, version + "_lib").resolve(strict=True)
        expected = library / filename
        installs[version] = (directory, library, expected, inspect(expected)[1])
    rng = random.Random(42)
    rows = []
    with args.output.open("x", newline="") as output:
        writer = None
        for run in range(1, args.runs + 1):
            order = list(enumerate(cases))
            rng.shuffle(order)
            for index, (topology, payload) in order:
                versions = ("before", "after")
                if (index + run) % 2 == 0:
                    versions = versions[::-1]
                for version in versions:
                    directory, library, expected, size = installs[version]
                    bench.BIN = directory
                    os.environ[BACKENDS[backend]] = os.pathsep.join(map(str, [library, *args.extra_lib]))
                    print(run, version, args.mode, topology, payload, flush=True)
                    with tempfile.TemporaryDirectory(prefix="lat-", dir="/tmp") as tmp:
                        maps = Path(tmp) / "maps"
                        metrics = bench.trial(args.mode, topology, payload, args.cpus,
                                              False, Path(tmp), maps)
                        wrapper(maps, args.mode, filename, expected)
                    row = dict(run=run, version=version, mode=args.mode, topology=topology,
                               payload=payload, wrapper_bytes=size, **metrics)
                    if writer is None:
                        writer = csv.DictWriter(output, fieldnames=list(row), lineterminator="\n")
                        writer.writeheader()
                    writer.writerow(row)
                    output.flush()
                    rows.append(row)
    return rows


def comparison(after, baseline):
    values = {}
    for k in METRICS:
        if baseline[k] <= 0:
            raise ValueError(f"Undefined ratio for {k}")
        values[k + "_ratio"] = after[k] / baseline[k]
    values["all_half"] = (all(r <= 0.5 for r in values.values())
                          and not after["lost"] and not after["missed"])
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", required=True, choices=[*BACKENDS, *bench.FIXED])
    parser.add_argument("--cases", nargs="+", choices=CASES)
    for variant in ("before", "after"):
        for part in ("bin", "lib"):
            parser.add_argument(f"--{variant}-{part}", type=Path, required=True)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--cpus", default=os.getenv("BENCH_CPUS", "0-15"))
    parser.add_argument("--ros-csv", type=Path)
    parser.add_argument("--extra-lib", type=Path, action="append", default=[],
                        help="Additional dependency search directory, repeatable")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    fixed = args.mode in bench.FIXED
    if args.runs <= 0:
        parser.error("Use a positive trial count")
    if fixed and (args.ros_csv or args.cases not in (None, ["ipc-image"])):
        parser.error("Fixed images only support IPC Image without a ROS 2 reference")
    cases = [tuple(x.split("-")) for x in (args.cases or (["ipc-image"] if fixed else CASES))]
    if len(set(cases)) != len(cases):
        parser.error("Repeated case")
    if args.ros_csv and args.mode not in ROS:
        parser.error("No matching ROS 2 backend. Omit --ros-csv for before/after comparisons.")
    refs = reference(args.ros_csv, ROS[args.mode], cases) if args.ros_csv else {}
    summary = args.output.with_suffix(".summary.csv")
    if summary.exists():
        parser.error(f"{summary} already exists")
    backend = {"fixed-c": "cyclone", "native-fixed": "native", "native-loan": "native"}.get(
        args.mode, args.mode)
    rows = measure(args, cases, backend)
    with summary.open("x", newline="") as out:
        writer = None
        for case in cases:
            pair = [summarize([r for r in rows if r["version"] == v
                               and (r["topology"], r["payload"]) == case], args.runs)
                    for v in ("before", "after")]
            before, after = pair
            targets = {"before": before}
            targets.update({m: data for (m, key), data in refs.items() if key == case})
            for label, target in targets.items():
                row = dict(mode=args.mode, topology=case[0], payload=case[1], reference=label,
                           **after, **{"ref_" + k: v for k, v in target.items()},
                           **comparison(after, target))
                if writer is None:
                    writer = csv.DictWriter(out, fieldnames=list(row), lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)


if __name__ == "__main__":
    main()
