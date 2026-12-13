#!/usr/bin/env python3
"""Measure the benchmark ELF and the union of its observed DSOs for each mode."""
import argparse
import collections
import csv
import functools
import os
from pathlib import Path
import re
import subprocess
import tempfile

from profile_native import BIN, FIXED, MODES


@functools.lru_cache(maxsize=None)
def inspect(path):
    # The source may be a system library. GNU strip writes only to our temp file.
    with tempfile.TemporaryDirectory() as tmp:
        dest = Path(tmp) / "stripped"
        subprocess.run(["strip", "--strip-unneeded", "-o", dest, path], check=True)
        stripped = dest.stat().st_size
    dynamic = subprocess.check_output(["readelf", "-dW", path], text=True,
                                      env=dict(os.environ, LC_ALL="C"))
    needed = sorted(re.findall(r"\(NEEDED\).*?\[(.*?)\]", dynamic))
    return path.stat().st_size, stripped, " ".join(needed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", type=Path, help="the .maps file from profile_native.py")
    parser.add_argument("--output", type=Path, default="footprint.csv")
    args = parser.parse_args()
    loaded = collections.defaultdict(set)
    for line in args.maps.read_text().splitlines():
        mode, path = line.split("\t", 1)
        loaded[mode].add(Path(path).resolve(strict=True))
    if not loaded:
        parser.error("Empty library manifest")
    with args.output.open("x", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["mode", "kind", "file", "bytes", "stripped_bytes", "needed"])
        for mode, libs in sorted(loaded.items()):
            executable = BIN / ("delivery_" + (MODES | FIXED)[mode])
            for path in [executable, *sorted(libs, key=lambda p: p.name)]:
                kind = "exe" if path == executable else "so"
                writer.writerow([mode, kind, path.name, *inspect(path)])
            total = sum(inspect(p)[1] for p in [executable, *libs])
            print(f"{mode}: {len(libs)} DSOs, {total / 2**20:.2f} MiB with stripped executable")


if __name__ == "__main__":
    main()
