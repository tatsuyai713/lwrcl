"""Generate Cyclone C++ message bindings and rmw_zenoh wire names."""
import argparse
import sys
import json
import re
import subprocess
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from expose_idl_members import _patch_cyclonedds_file

parser = argparse.ArgumentParser()
parser.add_argument("type")
parser.add_argument("output", type=Path)
parser.add_argument("--root", type=Path, required=True)
parser.add_argument("--share")
parser.add_argument("--idlc", default="idlc")
args = parser.parse_args()
types = args.type.split(",")
for msg in types:
    if not re.fullmatch(r"\w+/msg/\w+", msg):
        parser.error("expected package/msg/Type")

out = args.output
out.mkdir(exist_ok=True, parents=True)
sources = []
inputs = []


def generate(relative):
    if not re.fullmatch(r"(?:[A-Za-z0-9_]+/)*[A-Za-z0-9_]+\.idl", relative):
        parser.error(f"unsupported IDL path: {relative}")
    path = args.root / relative
    if path in inputs:
        return
    inputs.append(path)
    for dep in re.findall(r'^\s*#include\s+["<]([^">]+\.idl)', path.read_text(), re.M):
        local = Path(relative).parent / dep
        generate(str(local) if (args.root / local).is_file() else dep)
    dest = out / relative
    dest.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([args.idlc, "-l", "cxx", "-f", "case-sensitive", "-x", "final",
                    "-I", args.root, "-o", dest.parent, path], check=True)
    source = dest.with_suffix(".cpp")
    # Bare-metal libstdc++ lacks std::mutex. Only main accesses generated
    # types. The Zenoh receive thread copies bytes into a mailbox.
    code = source.read_text().replace("static std::mutex mtx;", "")
    code = code.replace("std::lock_guard<std::mutex> lock(mtx);", "")
    source.write_text(code)
    # Check wire counts before idlc resizes a sequence from untrusted data.
    header = dest.with_suffix(".hpp")
    code = re.sub(r"(?m)^( +)([^\n]+\.resize\((se_\d+)\);)",
                  r"\1if (!streamer.bytes_available(\3)) return false;\n\1\2",
                  header.read_text())
    header.write_text(code)
    fields = _patch_cyclonedds_file(header)
    code = source.read_text()
    for field in fields:
        code = code.replace(f"rhs.{field}()", f"rhs.{field}")
    source.write_text(code)
    msg = relative[:-4]
    name = path.stem
    aliases = f"""
public:
  using SharedPtr = std::shared_ptr<{name}>;
  using ConstSharedPtr = std::shared_ptr<const {name}>;
  using UniquePtr = std::unique_ptr<{name}>;
"""
    if msg in types:
        if args.share:
            description = Path(args.share) / (msg + ".json")
            if not description.is_file():
                parser.error(f"Missing ROS type description: {description}")
            hashes = json.loads(description.read_text())["type_hashes"]
            digest = next((h["hash_string"] for h in hashes if h["type_name"] == msg), "")
        else:
            bundled = Path(__file__).resolve().parents[2] / "data_types/src/ros-data-types-cyclonedds/src"
            description = Path(__file__).with_name("jazzy_hashes.json")
            hashes = json.loads(description.read_text())
            if args.root.resolve() != bundled.resolve() or msg not in hashes:
                parser.error(f"Set ROS_SHARE to the share directory containing {msg}.json")
            digest = hashes[msg]
        inputs.append(description)
        if not re.fullmatch("RIHS01_[0-9a-f]{64}", digest):
            parser.error("invalid ROS 2 type hash")
        key = f"{msg.split('/')[0]}::msg::dds_::{name}_/{digest}"
        aliases += f'  static constexpr const char *lwrcl_type_key = "{key}";\n'
    body = header.read_text().replace(f"class {name}\n{{", f"class {name}\n{{{aliases}")
    header.write_text("#include <memory>\n" + body)
    snake = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2",
                   re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1_\2", name)).lower()
    if snake != name:
        header.with_name(snake + ".hpp").write_text(f'#include "{name}.hpp"\n')
    sources.append(source)


for msg in types:
    generate(msg + ".idl")
# rclcpp.hpp exposes Time even when the selected topic does not use it.
generate("builtin_interfaces/msg/Time.idl")
(out / "message.hpp").write_text(
    f'#include "{types[0]}.hpp"\nusing Message = {types[0].replace("/", "::")};\n')
(out / "sources.cmake").write_text(
    'set(messages "' + ';'.join(map(str, sources)) + '")\n'
    'set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "' +
    ';'.join(map(str, inputs)) + '")\n')
