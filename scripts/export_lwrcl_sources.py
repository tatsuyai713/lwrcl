"""Collect project files read by the LWRCL library's translation units."""
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile


def dependencies(entry):
    directory = Path(entry["directory"])
    args = shlex.split(entry["command"])
    # Use CMake's exact includes and defines with GCC/Clang dependency output.
    # Do not overwrite the object file or the build system's depfile.
    output = args.index("-o")
    del args[output:output + 2]
    args.remove("-c")
    result = subprocess.check_output(args + ["-M", "-MT", "deps"], cwd=directory, text=True)
    for name in shlex.split(result.split(":", 1)[1].replace("\\\n", " ")):
        yield (directory / name.replace("$$", "$")).resolve()


def export(build):
    root = Path(__file__).resolve().parents[1] / "lwrcl"
    commands = json.loads((build / "compile_commands.json").read_text())
    sources = {}
    for entry in commands:
        if not any(flag in entry["command"] for flag in ("-Dlwrcl_EXPORTS", "-Dlwrcl_native_EXPORTS")):
            continue
        for path in dependencies(entry):
            if path == build / "profile/lwrcl_profile.hpp":
                sources[Path("common/include/lwrcl_profile.hpp")] = path
            elif root in path.parents and build not in path.parents:
                sources[path.relative_to(root)] = path
    if Path("common/src/common_runtime.cpp") not in sources:
        raise SystemExit("No LWRCL runtime found in compile_commands.json")
    dest = build / "src"
    with tempfile.TemporaryDirectory(dir=build) as tmp:
        stage = Path(tmp) / "src"
        for relative, path in sources.items():
            target = stage / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
        if dest.exists():
            shutil.rmtree(dest)
        stage.rename(dest)
    print(f"Exported {len(sources)} LWRCL source files to {dest}")


if __name__ == "__main__":
    export(Path(sys.argv[1]).resolve())
