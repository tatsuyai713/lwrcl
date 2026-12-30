#!/usr/bin/env python3
"""Render a complete balanced delivery experiment as Markdown."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import median

from profile_native import FIXED, MISS_PHASES, WORKLOAD


def aggregate(rows, runs, fixed=False, *, local_string=False, ipc_only=False):
    groups = defaultdict(list)
    for row in rows:
        groups[row["mode"], row["topology"], row["payload"]].append(row)
    modes = sorted({key[0] for key in groups})
    if sum((fixed, local_string, ipc_only)) > 1:
        raise ValueError("Select a single workload")
    if fixed:
        expected = {(mode, "ipc", "image") for mode in FIXED}
    elif local_string:
        expected = {(mode, "local", "string") for mode in modes}
    else:
        topologies = ("ipc",) if ipc_only else ("local", "ipc")
        expected = {(mode, t, p) for mode in modes for t in topologies for p in WORKLOAD}
    if not modes or runs < 1 or set(groups) != expected:
        raise ValueError("Incomplete experiment")
    result = {}
    for key, trials in groups.items():
        if sorted(int(t["run"]) for t in trials) != list(range(1, runs + 1)):
            raise ValueError(f"Missing or duplicate trial for {key}")
        if len({t["path"] for t in trials}) != 1:
            raise ValueError(f"Inconsistent delivery paths for {key}")
        for t in trials:
            if (int(t["scheduled"]) != WORKLOAD[key[2]][0] * 4 or
                    int(t["scheduled"]) != int(t["sent"]) + int(t["missed"]) or
                    int(t["sent"]) != int(t["received"]) + int(t["lost"]) or
                    int(t["duplicates"])):
                raise ValueError(f"Invalid delivery counts for {key}")
        data = {field: median(float(t[field]) for t in trials)
                for field in ("min_us", "p50_us", "p90_us", "p99_us", "cpu_pct", "delivered_hz",
                              "rss_kib", "pss_kib", "vmsize_kib")}
        data.update({field: sum(int(t[field]) for t in trials)
                     for field in ("missed", "lost", "late", "received", "scheduled")})
        # Old CSVs have only the total missed count. Do not attribute those
        # misses to scheduler wakeup or average a partial set of p99s.
        phases = (*MISS_PHASES, "missed_unknown")
        if any("missed_busy" in t for t in trials):
            for t in trials:
                if "missed_busy" not in t:
                    continue
                if (any(t.get(f) in ("", None) or int(t[f]) < 0 for f in phases) or
                        sum(int(t[f]) for f in phases) != int(t["missed"])):
                    raise ValueError(f"Invalid missed slot breakdown for {key}")
            for field in phases:
                data[field] = sum(int(t.get(field, t["missed"] if field == "missed_unknown" else 0))
                                  for t in trials)
            if all(t.get("p99_tx_delay_us") not in ("", None) for t in trials):
                data["p99_tx_delay_us"] = median(float(t["p99_tx_delay_us"]) for t in trials)
        if key[0] in ("zenoh", "ros-z", "autosar"):
            for metric in ("cpu_pct", "pss_kib", "rss_kib", "vmsize_kib"):
                daemon_key = "daemon_" + metric
                if any(t.get(daemon_key) in ("", None) for t in trials):
                    raise ValueError(f"Missing {daemon_key} for {key}")
                data[daemon_key] = median(float(t[daemon_key]) for t in trials)
                data["combined_" + metric] = median(
                    float(t[daemon_key]) + float(t[metric]) for t in trials)
        values = [float(t["p50_us"]) for t in trials]
        result[key] = dict(data, low=min(values), high=max(values), path=trials[0]["path"])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--runs", type=int, default=5)
    workload = parser.add_mutually_exclusive_group()
    workload.add_argument("--fixed-ipc", action="store_true")
    workload.add_argument("--local-string", action="store_true")
    workload.add_argument("--ipc-only", action="store_true")
    args = parser.parse_args()
    trials, manifest = ("fixed.csv", "fixed-files.csv") if args.fixed_ipc else ("delivery.csv", "footprint.csv")
    with (args.directory / trials).open() as f:
        data = aggregate(csv.DictReader(f), args.runs, args.fixed_ipc, local_string=args.local_string,
                         ipc_only=args.ipc_only)
    files = defaultdict(list)
    with (args.directory / manifest).open() as f:
        for row in csv.DictReader(f):
            files[row["mode"]].append(row)
    if set(files) != {key[0] for key in data}:
        parser.error("Modes differ between datasets")
    print("# Fixed VGA IPC including allocation and filling\n" if args.fixed_ipc else "# Same-host delivery\n")
    print(f"Counts are totals across {args.runs} runs. Other values are medians of trial statistics.")
    print("Latency in µs covers received samples. Brackets show the range of trial p50s.")
    print("Memory in MiB includes both endpoints. See the [protocol](../../README.md).")
    for topology in ("local", "ipc"):
        if args.ipc_only and topology != "ipc":
            continue
        for payload in WORKLOAD:
            if args.local_string and (topology, payload) != ("local", "string"):
                continue
            if args.fixed_ipc and (topology, payload) != ("ipc", "image"):
                continue
            print(f"\n## {topology} / {payload}\n")
            print("| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |")
            print("|---|---|" + "---:|" * 13)
            for mode in sorted(files):
                d = data[mode, topology, payload]
                print(("| {} | {path} | {min_us:.1f} | {p50_us:.1f} [{low:.1f}–{high:.1f}] | {p90_us:.1f} | "
                       "{p99_us:.1f} | {delivered_hz:.2f} | {received} / {scheduled} | {missed} | "
                       "{lost} | {late} | {cpu_pct:.2f} | ").format(mode, **d) +
                      " | ".join(f"{d[k + '_kib']/1024:.1f}" for k in ("pss", "rss", "vmsize")) + " |")
    timing = {key: d for key, d in data.items() if "missed_busy" in d}
    if timing:
        print("\n## Transmit schedule\n")
        print("Delay runs from the scheduled slot start to publish, including preparation. "
              "Miss counts show where the sender observed the expired slot.\n")
        print("| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |")
        print("|---|---|---|---:|---:|---:|---:|---:|")
        for (mode, topology, payload), d in sorted(timing.items()):
            delay = f"{d['p99_tx_delay_us']:.1f}" if "p99_tx_delay_us" in d else "—"
            print(f"| {mode} | {topology} | {payload} | {delay} | {d['missed_busy']} | "
                  f"{d['missed_wake']} | {d['missed_prepare']} | {d['missed_unknown']} |")
    services = {key: d for key, d in data.items() if "daemon_cpu_pct" in d}
    if services:
        print("\n## External processes\n")
        print("Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.")
        print("The endpoint-only tables above exclude these processes.\n")
        print("| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |")
        print("|---|---|---|" + "---:|" * 6)
        for (mode, topology, payload), d in sorted(services.items()):
            print(f"| {mode} | {topology} | {payload} | {d['daemon_cpu_pct']:.3f} | "
                  f"{d['daemon_pss_kib']/1024:.1f} | {d['daemon_rss_kib']/1024:.1f} | "
                  f"{d['daemon_vmsize_kib']/1024:.1f} | {d['combined_cpu_pct']:.2f} | "
                  f"{d['combined_pss_kib']/1024:.1f} |")
    print("\n## Observed files\n")
    print("| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |")
    print("|---|" + "---:|" * 6)
    for mode, rows in sorted(files.items()):
        exe, = [r for r in rows if r["kind"] == "exe"]
        print(f"| {mode} | {len(exe['needed'].split())} | {len(rows)-1} | "
              f"{int(exe['bytes'])/1024:.1f} | {int(exe['stripped_bytes'])/1024:.1f} | "
              f"{sum(int(r['bytes']) for r in rows)/2**20:.2f} | "
              f"{sum(int(r['stripped_bytes']) for r in rows)/2**20:.2f} |")

    print("\n## Wrapper, RMW and transport libraries\n")
    print("Selected libraries in KiB, already counted in the totals above. "
          "Static code is included in the ELF that contains it.\n")
    print("| Mode | File | As built | Stripped |")
    print("|---|---|---:|---:|")
    prefixes = ("liblwrcl", "librclcpp.", "librmw_", "libddsc", "libzenohc", "libfast",
                "libiceoryx", "libvsomeip", "libyaml-cpp")
    for mode, rows in sorted(files.items()):
        for row in rows:
            if row["file"].startswith(prefixes):
                print(f"| {mode} | `{row['file']}` | {int(row['bytes'])/1024:.1f} | "
                      f"{int(row['stripped_bytes'])/1024:.1f} |")

    builds = args.directory / "build.csv"
    if builds.is_file() and not args.fixed_ipc:
        durations = defaultdict(list)
        with builds.open() as f:
            for row in csv.DictReader(f):
                durations[row["backend"], row["jobs"]].append(float(row["seconds"]))
        print("\n## Clean Release wrapper builds\n")
        print("| Backend | Jobs | Runs | Median (s) | Range (s) |")
        print("|---|---:|---:|---:|---:|")
        for (backend, jobs), samples in sorted(durations.items()):
            print(f"| {backend} | {jobs} | {len(samples)} | {median(samples):.2f} | "
                  f"{min(samples):.2f}–{max(samples):.2f} |")


if __name__ == "__main__":
    main()
