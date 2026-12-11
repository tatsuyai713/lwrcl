#!/usr/bin/env python3
"""
generate_ros2_type_hashes.py

Compute REP-2016 RIHS01 type hashes from ROS 2 IDL files (CycloneDDS data_types)
and optionally emit a C++ header providing `lwrcl::zenoh_compat::type_hash<T>()`
for rmw_zenoh_cpp wire compatibility.

Usage:
  generate_ros2_type_hashes.py --idl-root <dir> [--output <header.hpp>] [--verify-ros-share <dir>]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

BASE_TYPE_IDS: Dict[str, int] = {
    "nested": 1,
    "int8": 2,
    "uint8": 3,
    "int16": 4,
    "uint16": 5,
    "int32": 6,
    "uint32": 7,
    "int64": 8,
    "uint64": 9,
    "float": 10,
    "double": 11,
    "long double": 12,
    "char": 13,
    "wchar": 14,
    "boolean": 15,
    "octet": 16,
    "string": 17,
    "wstring": 18,
}

ARRAY_OFFSET = 48
BOUNDED_SEQ_OFFSET = 96
UNBOUNDED_SEQ_OFFSET = 144
FIXED_STRING_OFFSET = 2   # 17->19, 18->20
BOUNDED_STRING_OFFSET = 4 # 17->21, 18->22

# Built-in ServiceEventInfo definition for ROS 2 service RIHS01 hashes
SERVICE_EVENT_INFO_DESC = {
    "type_name": "service_msgs/msg/ServiceEventInfo",
    "fields": [
        {"name": "event_type", "type": {"type_id": 3, "capacity": 0, "string_capacity": 0, "nested_type_name": ""}},
        {"name": "stamp", "type": {"type_id": 1, "capacity": 0, "string_capacity": 0, "nested_type_name": "builtin_interfaces/msg/Time"}},
        {"name": "client_gid", "type": {"type_id": 51, "capacity": 16, "string_capacity": 0, "nested_type_name": ""}},
        {"name": "sequence_number", "type": {"type_id": 8, "capacity": 0, "string_capacity": 0, "nested_type_name": ""}},
    ],
}


def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r"(?m)^\s*#[^\n]*", "", text)
    return text


def normalize_base_type(raw: str) -> str:
    raw = re.sub(r"\s+", " ", raw.strip())
    mapping = {
        "unsigned short": "uint16",
        "unsigned long": "uint32",
        "unsigned long long": "uint64",
        "short": "int16",
        "long": "int32",
        "long long": "int64",
    }
    return mapping.get(raw, raw)


def parse_idl_structs(idl_path: Path) -> Tuple[List[Tuple[str, List[Tuple[str, str]]]], Dict[str, int]]:
    """Return list of (ros_type_name, [(field_name, raw_type_str)]) and constants."""
    text = strip_comments(idl_path.read_text(encoding="utf-8"))
    constants: Dict[str, int] = {}

    # Track nested modules and structs
    lines = text.splitlines()
    # Tokenize by braces and semicolons in a lightweight recursive descent
    tokens = re.findall(r'\{|\}|;|[^\{\};]+', text)

    module_stack: List[str] = []
    in_struct: Optional[str] = None
    struct_fields: List[Tuple[str, str]] = []
    structs: List[Tuple[str, List[Tuple[str, str]]]] = []
    brace_stack: List[str] = []

    i = 0
    while i < len(tokens):
        tok = tokens[i].strip()
        i += 1
        if not tok:
            continue
        if tok == "{":
            # Look at previous statement? Handled below via lookahead
            continue
        if tok == "}":
            if brace_stack:
                kind = brace_stack.pop()
                if kind == "module" and module_stack:
                    module_stack.pop()
                elif kind == "struct" and in_struct is not None:
                    structs.append((in_struct, struct_fields))
                    in_struct = None
                    struct_fields = []
            continue
        if tok == ";":
            continue

        # Check if next token is '{'
        if i < len(tokens) and tokens[i].strip() == "{":
            # Remove annotations before module/struct
            clean_tok = re.sub(r'@\w+\s*\([^)]*\)', '', tok)
            clean_tok = re.sub(r'@\w+', '', clean_tok).strip()
            m_mod = re.match(r'^module\s+(\w+)$', clean_tok)
            m_str = re.match(r'^struct\s+(\w+)$', clean_tok)
            if m_mod:
                module_stack.append(m_mod.group(1))
                brace_stack.append("module")
                i += 1
                continue
            if m_str:
                in_struct = "/".join(module_stack + [m_str.group(1)])
                struct_fields = []
                brace_stack.append("struct")
                i += 1
                continue

        # Statement inside module or struct
        if in_struct is not None:
            # Remove annotations like @default(...) or @verbatim(...)
            stmt = re.sub(r'@\w+\s*\([^)]*\)', '', tok)
            stmt = re.sub(r'@\w+', '', stmt).strip()
            if not stmt:
                continue
            # Check for array typedef or field: `<type> <name>[<size>]` or `<type> <name>`
            # Handle `typedef ...` outside or inside
            m_field = re.match(r'^(.+?)\s+(\w+(?:\s*\[[^\]]+\])?)$', stmt)
            if m_field:
                ftype = m_field.group(1).strip()
                fname_part = m_field.group(2).strip()
                m_arr = re.match(r'^(\w+)\s*\[([^\]]+)\]$', fname_part)
                if m_arr:
                    fname = m_arr.group(1)
                    arr_sz = m_arr.group(2).strip()
                    ftype = f"__array__<{ftype}, {arr_sz}>"
                else:
                    fname = fname_part
                struct_fields.append((fname, ftype))
        else:
            # Check const definitions like `const uint32 FOO = 10`
            m_const = re.match(r'^const\s+\S+\s+(\w+)\s*=\s*(\d+)$', tok)
            if m_const:
                constants[m_const.group(1)] = int(m_const.group(2))
            # Handle typedef `<type> <alias>[N];` used in ROS 2 IDL for arrays (e.g. `typedef double double__9[9];`)
            m_td = re.match(r'^typedef\s+(.+?)\s+(\w+)\s*\[([^\]]+)\]$', tok)
            if m_td:
                base_t = m_td.group(1).strip()
                alias = m_td.group(2).strip()
                arr_sz = m_td.group(3).strip()
                constants[f"__typedef__{alias}"] = (base_t, arr_sz)  # type: ignore

    return structs, constants


def resolve_field_type(
    raw_type: str,
    current_pkg: str,
    typedefs: Dict[str, Tuple[str, str]],
) -> dict:
    raw = raw_type.strip()
    is_array = False
    is_seq = False
    cap = 0

    # Unwrap typedef array alias (e.g. `double__9` or `uint8__16`)
    bare = raw.split("::")[-1]
    if bare in typedefs:
        base_t, arr_sz = typedefs[bare]
        raw = f"__array__<{base_t}, {arr_sz}>"

    m_arr = re.match(r"^__array__<(.+),\s*(\d+)>$", raw)
    if m_arr:
        is_array = True
        raw = m_arr.group(1).strip()
        cap = int(m_arr.group(2))
        bare = raw.split("::")[-1]
        if bare in typedefs:
            # nested typedef shouldn't happen, but safe
            pass

    m_seq = re.match(r"^sequence<(.+)>$", raw)
    if m_seq:
        is_seq = True
        inner = m_seq.group(1).strip()
        # Check bounded sequence: `sequence<T, N>`
        # Split on last comma outside <>
        depth = 0
        split_idx = -1
        for idx, ch in enumerate(inner):
            if ch == "<":
                depth += 1
            elif ch == ">":
                depth -= 1
            elif ch == "," and depth == 0:
                split_idx = idx
        if split_idx >= 0:
            raw = inner[:split_idx].strip()
            cap = int(inner[split_idx + 1 :].strip())
        else:
            raw = inner
            cap = 0

    # Check bounded string: `string<N>` or `wstring<N>`
    str_cap = 0
    m_bstr = re.match(r"^(w?string)<(\d+)>$", raw)
    if m_bstr:
        raw = m_bstr.group(1)
        str_cap = int(m_bstr.group(2))

    norm = normalize_base_type(raw)
    nested_name = ""
    if norm in BASE_TYPE_IDS:
        base_id = BASE_TYPE_IDS[norm]
        if base_id in (17, 18) and str_cap > 0:
            base_id += BOUNDED_STRING_OFFSET
    else:
        base_id = BASE_TYPE_IDS["nested"]
        # Convert `pkg::msg::Name` or `Name` to `pkg/msg/Name`
        if "::" in norm:
            parts = [p for p in norm.split("::") if p]
            nested_name = "/".join(parts)
        else:
            nested_name = f"{current_pkg}/msg/{norm}"

    if is_array:
        type_id = base_id + ARRAY_OFFSET
    elif is_seq:
        type_id = base_id + (BOUNDED_SEQ_OFFSET if cap > 0 else UNBOUNDED_SEQ_OFFSET)
    else:
        type_id = base_id

    return {
        "type_id": type_id,
        "capacity": cap,
        "string_capacity": str_cap,
        "nested_type_name": nested_name,
    }


def collect_all_types(idl_root: Path) -> Tuple[Dict[str, dict], List[str]]:
    """Parse all IDLs under idl_root and return (type_descriptions, services)."""
    raw_structs: Dict[str, List[Tuple[str, str]]] = {}
    typedefs: Dict[str, Tuple[str, str]] = {}
    services: List[str] = []

    for idl_path in sorted(idl_root.rglob("*.idl")):
        rel = idl_path.relative_to(idl_root)
        # Skip action or non-pkg files if any; expect <pkg>/<subdir>/<Name>.idl
        if len(rel.parts) < 3:
            continue
        pkg = rel.parts[0]
        subdir = rel.parts[1]
        stem = idl_path.stem
        if subdir == "srv":
            services.append(f"{pkg}/srv/{stem}")
        structs, consts = parse_idl_structs(idl_path)
        for k, v in consts.items():
            if k.startswith("__typedef__"):
                typedefs[k[len("__typedef__"):]] = v  # type: ignore
        for sname, fields in structs:
            raw_structs[sname] = fields

    type_descs: Dict[str, dict] = {
        "service_msgs/msg/ServiceEventInfo": SERVICE_EVENT_INFO_DESC
    }

    for sname, fields in raw_structs.items():
        pkg = sname.split("/")[0]
        desc_fields = []
        if not fields:
            desc_fields.append({
                "name": "structure_needs_at_least_one_member",
                "type": {"type_id": 3, "capacity": 0, "string_capacity": 0, "nested_type_name": ""},
            })
        else:
            for fname, ftype in fields:
                ft = resolve_field_type(ftype, pkg, typedefs)
                desc_fields.append({"name": fname, "type": ft})
        type_descs[sname] = {"type_name": sname, "fields": desc_fields}

    # Add synthetic service top-level descriptions
    for srv_name in services:
        req_name = f"{srv_name}_Request"
        resp_name = f"{srv_name}_Response"
        evt_name = f"{srv_name}_Event"
        if req_name in type_descs and resp_name in type_descs:
            type_descs[evt_name] = {
                "type_name": evt_name,
                "fields": [
                    {"name": "info", "type": {"type_id": 1, "capacity": 0, "string_capacity": 0, "nested_type_name": "service_msgs/msg/ServiceEventInfo"}},
                    {"name": "request", "type": {"type_id": 97, "capacity": 1, "string_capacity": 0, "nested_type_name": req_name}},
                    {"name": "response", "type": {"type_id": 97, "capacity": 1, "string_capacity": 0, "nested_type_name": resp_name}},
                ],
            }
            type_descs[srv_name] = {
                "type_name": srv_name,
                "fields": [
                    {"name": "request_message", "type": {"type_id": 1, "capacity": 0, "string_capacity": 0, "nested_type_name": req_name}},
                    {"name": "response_message", "type": {"type_id": 1, "capacity": 0, "string_capacity": 0, "nested_type_name": resp_name}},
                    {"name": "event_message", "type": {"type_id": 1, "capacity": 0, "string_capacity": 0, "nested_type_name": evt_name}},
                ],
            }

    return type_descs, services


def compute_rihs01(type_name: str, type_descs: Dict[str, dict]) -> Optional[str]:
    if type_name not in type_descs:
        return None
    visited: Dict[str, dict] = {}

    def walk(tname: str) -> None:
        td = type_descs.get(tname)
        if not td:
            return
        for f in td["fields"]:
            nt = f["type"]["nested_type_name"]
            if nt and nt not in visited:
                if nt in type_descs:
                    visited[nt] = type_descs[nt]
                    walk(nt)

    walk(type_name)
    refs = [visited[k] for k in sorted(visited.keys())]
    msg = {
        "type_description": type_descs[type_name],
        "referenced_type_descriptions": refs,
    }
    payload = json.dumps(msg, separators=(", ", ": ")).encode("utf-8")
    return "RIHS01_" + hashlib.sha256(payload).hexdigest()


def verify_against_ros_share(type_descs: Dict[str, dict], ros_share: Path) -> Tuple[int, int]:
    matched = 0
    mismatched = 0
    for jf in sorted(ros_share.rglob("*.json")):
        try:
            data = json.loads(jf.read_text(encoding="utf-8"))
        except Exception:
            continue
        hashes = data.get("type_hashes")
        if not hashes:
            continue
        tname = hashes[0].get("type_name")
        expected = hashes[0].get("hash_string")
        if not tname or not expected or tname not in type_descs:
            continue
        actual = compute_rihs01(tname, type_descs)
        if actual == expected:
            matched += 1
        else:
            mismatched += 1
            print(f"[MISMATCH] {tname}: actual={actual} expected={expected}", file=sys.stderr)
    return matched, mismatched


def load_ros_share_hashes(ros_share: Path) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for jf in sorted(ros_share.rglob("*.json")):
        try:
            data = json.loads(jf.read_text(encoding="utf-8"))
        except Exception:
            continue
        hashes = data.get("type_hashes")
        if not hashes:
            continue
        tname = hashes[0].get("type_name")
        h = hashes[0].get("hash_string")
        if tname and h:
            out[tname] = h
    return out


def ros_to_dds_type_name(ros_type: str) -> str:
    parts = ros_type.split("/")
    if len(parts) == 3:
        pkg, sub, cls = parts
        return f"{pkg}::{sub}::dds_::{cls}_"
    return ros_type


def emit_cpp_header(type_descs: Dict[str, dict], output_path: Path, overrides: Optional[Dict[str, str]] = None) -> None:
    overrides = overrides or {}
    lines: List[str] = [
        "#ifndef LWRCL_ZENOH_TYPE_HASHES_HPP_",
        "#define LWRCL_ZENOH_TYPE_HASHES_HPP_",
        "",
        "// Auto-generated by generate_ros2_type_hashes.py (REP-2016 RIHS01)",
        "",
        "#include <string>",
        "#include <unordered_map>",
        "",
        "namespace lwrcl",
        "{",
        "  namespace zenoh_compat",
        "  {",
        "    inline const std::string &lookup_type_hash(const std::string &dds_type_name)",
        "    {",
        "      static const std::unordered_map<std::string, std::string> kHashes = {",
    ]

    entries: List[Tuple[str, str]] = []
    seen_dds: set = set()
    for tname in sorted(type_descs.keys()):
        if tname.startswith("service_msgs/") or tname.endswith("_Event"):
            continue
        h = overrides.get(tname) or compute_rihs01(tname, type_descs)
        if h:
            dds_name = ros_to_dds_type_name(tname)
            if dds_name not in seen_dds:
                seen_dds.add(dds_name)
                entries.append((dds_name, h))

    for dds_name, h in entries:
        lines.append(f'          {{"{dds_name}", "{h}"}},')

    lines.extend([
        "      };",
        '      static const std::string kFallback = "RIHS01_0000000000000000000000000000000000000000000000000000000000000000";',
        "      auto it = kHashes.find(dds_type_name);",
        "      return (it != kHashes.end()) ? it->second : kFallback;",
        "    }",
        "  } // namespace zenoh_compat",
        "} // namespace lwrcl",
        "",
        "#endif // LWRCL_ZENOH_TYPE_HASHES_HPP_",
    ])
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--idl-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--verify-ros-share", type=Path, default=None)
    parser.add_argument("--prefer-ros-share", type=Path, default=None)
    args = parser.parse_args()

    type_descs, services = collect_all_types(args.idl_root)
    print(f"[generate_ros2_type_hashes] Parsed {len(type_descs)} types ({len(services)} services).")

    overrides: Dict[str, str] = {}
    if args.prefer_ros_share and args.prefer_ros_share.is_dir():
        overrides = load_ros_share_hashes(args.prefer_ros_share)
        print(f"[generate_ros2_type_hashes] Loaded {len(overrides)} official hashes from {args.prefer_ros_share}.")

    if args.verify_ros_share and args.verify_ros_share.is_dir():
        matched, mismatched = verify_against_ros_share(type_descs, args.verify_ros_share)
        print(f"[generate_ros2_type_hashes] Verified against {args.verify_ros_share}: {matched} matched, {mismatched} mismatched.")
        if mismatched > 0:
            return 1

    if args.output:
        emit_cpp_header(type_descs, args.output, overrides=overrides)
        print(f"[generate_ros2_type_hashes] Wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
