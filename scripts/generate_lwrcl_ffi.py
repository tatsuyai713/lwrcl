#!/usr/bin/env python3

import argparse
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple


def camel_to_snake(name: str) -> str:
    name = re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1_\2", name)
    name = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name)
    return name.lower()


def snake_to_pascal(name: str) -> str:
    return "".join(part.capitalize() for part in name.split("_"))


PRIMITIVE_ALIASES: Dict[str, str] = {
    "bool": "boolean",
    "boolean": "boolean",
    "octet": "octet",
    "char": "char",
    "int8": "int8",
    "uint8": "uint8",
    "int16": "int16",
    "uint16": "uint16",
    "int32": "int32",
    "uint32": "uint32",
    "int64": "int64",
    "uint64": "uint64",
    "float": "float",
    "float32": "float",
    "double": "double",
    "float64": "double",
    "short": "int16",
    "unsigned short": "uint16",
    "long": "int32",
    "unsigned long": "uint32",
    "long long": "int64",
    "unsigned long long": "uint64",
}

C_FFI_TYPES: Dict[str, str] = {
    "boolean": "uint8_t",
    "octet": "uint8_t",
    "char": "int8_t",
    "int8": "int8_t",
    "uint8": "uint8_t",
    "int16": "int16_t",
    "uint16": "uint16_t",
    "int32": "int32_t",
    "uint32": "uint32_t",
    "int64": "int64_t",
    "uint64": "uint64_t",
    "float": "float",
    "double": "double",
}

DART_FFI_TYPES: Dict[str, str] = {
    "boolean": "Uint8",
    "octet": "Uint8",
    "char": "Int8",
    "int8": "Int8",
    "uint8": "Uint8",
    "int16": "Int16",
    "uint16": "Uint16",
    "int32": "Int32",
    "uint32": "Uint32",
    "int64": "Int64",
    "uint64": "Uint64",
    "float": "Float",
    "double": "Double",
}

# Dart native-interop signature types (Uint8/Int8/etc. -> int, Float/Double -> double)
DART_FFI_DART_TYPES: Dict[str, str] = {
    "boolean": "int",
    "octet": "int",
    "char": "int",
    "int8": "int",
    "uint8": "int",
    "int16": "int",
    "uint16": "int",
    "int32": "int",
    "uint32": "int",
    "int64": "int",
    "uint64": "int",
    "float": "double",
    "double": "double",
}

DART_TYPES: Dict[str, str] = {
    "boolean": "bool",
    "octet": "int",
    "char": "int",
    "int8": "int",
    "uint8": "int",
    "int16": "int",
    "uint16": "int",
    "int32": "int",
    "uint32": "int",
    "int64": "int",
    "uint64": "int",
    "float": "double",
    "double": "double",
}


@dataclass
class FieldDef:
    name: str
    base_type: str
    is_sequence: bool
    is_array: bool
    array_len: Optional[int]
    seq_bound: Optional[int]
    is_string: bool
    is_primitive: bool
    is_nested: bool
    nested_pkg: Optional[str]
    nested_sub: str
    nested_name: Optional[str]
    is_enum: bool = False


@dataclass
class MessageDef:
    pkg: str
    sub: str  # "msg" or "srv"
    name: str
    fields: List[FieldDef]
    include_stem: str  # snake_case header stem (without .hpp)


@dataclass
class ServiceDef:
    pkg: str
    name: str
    request: MessageDef
    response: MessageDef
    include_stems: List[str]


def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//.*", "", text)
    return text


def parse_type(
    type_str: str, local_enums: Optional[Set[str]] = None
) -> Tuple[bool, bool, bool, Optional[str], str, Optional[str], str, bool]:
    type_str = type_str.strip()

    if type_str == "string":
        return True, False, False, None, "msg", None, "string", False

    for alias_key in sorted(PRIMITIVE_ALIASES.keys(), key=len, reverse=True):
        if type_str == alias_key:
            normalized = PRIMITIVE_ALIASES[alias_key]
            return False, True, False, None, "msg", None, normalized, False

    if local_enums and type_str in local_enums:
        return False, True, False, None, "msg", None, "int32", True

    if "::" in type_str:
        parts = type_str.split("::")
        if len(parts) >= 3 and parts[-2] in ("msg", "srv"):
            return False, False, True, parts[-3], parts[-2], parts[-1], type_str, False
        return False, False, True, parts[0], "msg", parts[-1], type_str, False

    return False, False, True, None, "msg", type_str, type_str, False


def parse_idl_structs(path: Path, sub: str) -> List[MessageDef]:
    text = strip_comments(path.read_text(encoding="utf-8"))
    pkg = path.parent.parent.name
    include_stem = camel_to_snake(path.stem)
    local_enums = set(re.findall(r"\benum\s+(\w+)\s*\{", text))
    results: List[MessageDef] = []

    for match in re.finditer(r"struct\s+(\w+)\s*\{(.*?)\};", text, flags=re.S):
        name = match.group(1)
        body = match.group(2)
        fields: List[FieldDef] = []
        for raw in body.split(";"):
            line = raw.strip()
            if not line or line.startswith("const "):
                continue
            seq_match = re.match(r"sequence\s*<\s*(.+?)(?:\s*,\s*(\d+))?\s*>\s+(\w+)$", line)
            if seq_match:
                type_str = seq_match.group(1).strip()
                seq_bound = seq_match.group(2)
                name_str = seq_match.group(3)
                is_string, is_primitive, is_nested, nested_pkg, nested_sub, nested_name, base_type, is_enum = parse_type(type_str, local_enums)
                fields.append(
                    FieldDef(
                        name=name_str,
                        base_type=base_type,
                        is_sequence=True,
                        is_array=False,
                        array_len=None,
                        seq_bound=int(seq_bound) if seq_bound else None,
                        is_string=is_string,
                        is_primitive=is_primitive,
                        is_nested=is_nested,
                        nested_pkg=nested_pkg,
                        nested_sub=nested_sub,
                        nested_name=nested_name,
                        is_enum=is_enum,
                    )
                )
                continue
            array_match = re.match(r"(.+?)\s+(\w+)\s*\[(\d+)\]$", line)
            if array_match:
                type_str = array_match.group(1).strip()
                name_str = array_match.group(2)
                length = int(array_match.group(3))
                is_string, is_primitive, is_nested, nested_pkg, nested_sub, nested_name, base_type, is_enum = parse_type(type_str, local_enums)
                fields.append(
                    FieldDef(
                        name=name_str,
                        base_type=base_type,
                        is_sequence=False,
                        is_array=True,
                        array_len=length,
                        seq_bound=None,
                        is_string=is_string,
                        is_primitive=is_primitive,
                        is_nested=is_nested,
                        nested_pkg=nested_pkg,
                        nested_sub=nested_sub,
                        nested_name=nested_name,
                        is_enum=is_enum,
                    )
                )
                continue
            scalar_match = re.match(r"(.+?)\s+(\w+)$", line)
            if scalar_match:
                type_str = scalar_match.group(1).strip()
                name_str = scalar_match.group(2)
                is_string, is_primitive, is_nested, nested_pkg, nested_sub, nested_name, base_type, is_enum = parse_type(type_str, local_enums)
                fields.append(
                    FieldDef(
                        name=name_str,
                        base_type=base_type,
                        is_sequence=False,
                        is_array=False,
                        array_len=None,
                        seq_bound=None,
                        is_string=is_string,
                        is_primitive=is_primitive,
                        is_nested=is_nested,
                        nested_pkg=nested_pkg,
                        nested_sub=nested_sub,
                        nested_name=nested_name,
                        is_enum=is_enum,
                    )
                )
                continue

        for field in fields:
            if field.is_nested and field.nested_pkg is None:
                field.nested_pkg = pkg
        results.append(MessageDef(pkg=pkg, sub=sub, name=name, fields=fields, include_stem=include_stem))
    return results


def load_active_packages(idl_root: Path) -> Optional[Set[str]]:
    cmake_file = idl_root / "CMakeLists.txt"
    if not cmake_file.exists():
        return None
    pkgs = set(re.findall(r"add_subdirectory\(\s*([A-Za-z0-9_]+)\s*\)", cmake_file.read_text(encoding="utf-8")))
    return pkgs or None


def find_messages_and_services(idl_root: Path) -> Tuple[List[MessageDef], List[ServiceDef]]:
    active_pkgs = load_active_packages(idl_root)
    messages: List[MessageDef] = []
    srv_structs: Dict[Tuple[str, str], MessageDef] = {}

    for path in sorted(idl_root.rglob("msg/*.idl")):
        if not path.is_file():
            continue
        pkg = path.parent.parent.name
        if active_pkgs is not None and pkg not in active_pkgs:
            continue
        messages.extend(parse_idl_structs(path, "msg"))

    for path in sorted(idl_root.rglob("srv/*.idl")):
        if not path.is_file():
            continue
        pkg = path.parent.parent.name
        if active_pkgs is not None and pkg not in active_pkgs:
            continue
        for m in parse_idl_structs(path, "srv"):
            messages.append(m)
            srv_structs[(m.pkg, m.name)] = m

    services: List[ServiceDef] = []
    for (pkg, struct_name), req_msg in sorted(srv_structs.items()):
        if not struct_name.endswith("_Request"):
            continue
        srv_name = struct_name[:-len("_Request")]
        resp_msg = srv_structs.get((pkg, f"{srv_name}_Response"))
        if resp_msg is None:
            continue
        stems = sorted({req_msg.include_stem, resp_msg.include_stem})
        services.append(ServiceDef(pkg=pkg, name=srv_name, request=req_msg, response=resp_msg, include_stems=stems))

    return messages, services


def dart_class_name(pkg: str, name: str) -> str:
    return f"{snake_to_pascal(pkg)}{name}"


def msg_suffix(msg: MessageDef) -> str:
    return f"{msg.pkg}__{msg.sub}__{msg.name}"


def msg_cpp_type(msg: MessageDef) -> str:
    return f"{msg.pkg}::{msg.sub}::{msg.name}"


def generate_header(messages: List[MessageDef], services: List[ServiceDef]) -> str:
    lines: List[str] = []
    lines.append("#ifndef LWRCL_FFI_GENERATED_H_")
    lines.append("#define LWRCL_FFI_GENERATED_H_")
    lines.append("")
    lines.append("// This file is generated. Do not edit.")
    lines.append("")
    lines.append("#include <stddef.h>")
    lines.append("#include <stdint.h>")
    lines.append("")
    lines.append("#ifndef LWRCL_FFI_API")
    lines.append("#define LWRCL_FFI_API")
    lines.append("#endif")
    lines.append("")
    lines.append("#ifdef __cplusplus")
    lines.append("extern \"C\" {")
    lines.append("#endif")
    lines.append("")

    for msg in messages:
        suffix = msg_suffix(msg)
        lines.append(f"typedef struct lwrcl_msg__{suffix}_t lwrcl_msg__{suffix}_t;")
        if msg.sub == "msg":
            lines.append(f"typedef struct lwrcl_publisher__{suffix}_t lwrcl_publisher__{suffix}_t;")
            lines.append(f"typedef struct lwrcl_subscription__{suffix}_t lwrcl_subscription__{suffix}_t;")
            lines.append(
                f"typedef void (*lwrcl_ffi_subscription_callback__{suffix}_t)(const lwrcl_msg__{suffix}_t *msg, void *user_data);"
            )
    for srv in services:
        srv_suffix = f"{srv.pkg}__srv__{srv.name}"
        lines.append(f"typedef struct lwrcl_service__{srv_suffix}_t lwrcl_service__{srv_suffix}_t;")
        lines.append(f"typedef struct lwrcl_client__{srv_suffix}_t lwrcl_client__{srv_suffix}_t;")
        lines.append(f"typedef struct lwrcl_future__{srv_suffix}_t lwrcl_future__{srv_suffix}_t;")
    lines.append("")

    for msg in messages:
        suffix = msg_suffix(msg)
        lines.append(f"LWRCL_FFI_API lwrcl_msg__{suffix}_t *lwrcl_ffi_msg_create__{suffix}(void);")
        lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_destroy__{suffix}(lwrcl_msg__{suffix}_t *msg);")
        lines.append("")
        if msg.sub == "msg":
            lines.append(f"LWRCL_FFI_API lwrcl_publisher__{suffix}_t *lwrcl_ffi_publisher_create__{suffix}(lwrcl_node_t *node, const char *topic, uint16_t depth);")
            lines.append(f"LWRCL_FFI_API lwrcl_publisher__{suffix}_t *lwrcl_ffi_publisher_create_with_qos__{suffix}(lwrcl_node_t *node, const char *topic, const lwrcl_qos_t *qos);")
            lines.append(f"LWRCL_FFI_API void lwrcl_ffi_publisher_destroy__{suffix}(lwrcl_publisher__{suffix}_t *publisher);")
            lines.append(f"LWRCL_FFI_API int lwrcl_ffi_publisher_publish__{suffix}(lwrcl_publisher__{suffix}_t *publisher, const lwrcl_msg__{suffix}_t *msg);")
            lines.append(f"LWRCL_FFI_API int32_t lwrcl_ffi_publisher_get_subscriber_count__{suffix}(lwrcl_publisher__{suffix}_t *publisher);")
            lines.append("")
            lines.append(f"LWRCL_FFI_API lwrcl_subscription__{suffix}_t *lwrcl_ffi_subscription_create__{suffix}(lwrcl_node_t *node, const char *topic, uint16_t depth);")
            lines.append(f"LWRCL_FFI_API lwrcl_subscription__{suffix}_t *lwrcl_ffi_subscription_create_with_qos__{suffix}(lwrcl_node_t *node, const char *topic, const lwrcl_qos_t *qos);")
            lines.append(f"LWRCL_FFI_API void lwrcl_ffi_subscription_destroy__{suffix}(lwrcl_subscription__{suffix}_t *subscription);")
            lines.append(f"LWRCL_FFI_API int lwrcl_ffi_subscription_has_message__{suffix}(lwrcl_subscription__{suffix}_t *subscription);")
            lines.append(f"LWRCL_FFI_API size_t lwrcl_ffi_subscription_get_message_count__{suffix}(lwrcl_subscription__{suffix}_t *subscription);")
            lines.append(f"LWRCL_FFI_API int32_t lwrcl_ffi_subscription_get_publisher_count__{suffix}(lwrcl_subscription__{suffix}_t *subscription);")
            lines.append(f"LWRCL_FFI_API int lwrcl_ffi_subscription_take__{suffix}(lwrcl_subscription__{suffix}_t *subscription, lwrcl_msg__{suffix}_t *out_msg);")
            lines.append(f"LWRCL_FFI_API void lwrcl_ffi_subscription_set_callback__{suffix}(lwrcl_subscription__{suffix}_t *subscription, lwrcl_ffi_subscription_callback__{suffix}_t callback, void *user_data);")
            lines.append("")

        for field in msg.fields:
            field_suffix = f"{suffix}__{field.name}"
            if field.is_sequence or field.is_array:
                lines.append(f"LWRCL_FFI_API size_t lwrcl_ffi_msg_get__{field_suffix}_size(lwrcl_msg__{suffix}_t *msg);")
                if field.is_sequence:
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_resize__{field_suffix}(lwrcl_msg__{suffix}_t *msg, size_t size);")
                if field.is_string:
                    lines.append(f"LWRCL_FFI_API int lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, char **out_data, size_t *out_length);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, const char *data, size_t length);")
                elif field.is_primitive:
                    c_type = C_FFI_TYPES[field.base_type]
                    lines.append(f"LWRCL_FFI_API {c_type} lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, {c_type} value);")
                else:
                    nested_suffix = f"{field.nested_pkg}__{field.nested_sub}__{field.nested_name}"
                    lines.append(f"LWRCL_FFI_API lwrcl_msg__{nested_suffix}_t *lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, const lwrcl_msg__{nested_suffix}_t *value);")
                lines.append("")
            else:
                if field.is_string:
                    lines.append(f"LWRCL_FFI_API int lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg, char **out_data, size_t *out_length);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, const char *data, size_t length);")
                elif field.is_primitive:
                    c_type = C_FFI_TYPES[field.base_type]
                    lines.append(f"LWRCL_FFI_API {c_type} lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, {c_type} value);")
                else:
                    nested_suffix = f"{field.nested_pkg}__{field.nested_sub}__{field.nested_name}"
                    lines.append(f"LWRCL_FFI_API lwrcl_msg__{nested_suffix}_t *lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg);")
                    lines.append(f"LWRCL_FFI_API void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, const lwrcl_msg__{nested_suffix}_t *value);")
                lines.append("")

    for srv in services:
        srv_suffix = f"{srv.pkg}__srv__{srv.name}"
        req_suffix = msg_suffix(srv.request)
        resp_suffix = msg_suffix(srv.response)
        lines.append(
            f"typedef void (*lwrcl_ffi_service_callback__{srv_suffix}_t)(const lwrcl_msg__{req_suffix}_t *request, lwrcl_msg__{resp_suffix}_t *response, void *user_data);"
        )
        lines.append("")
        lines.append(f"LWRCL_FFI_API lwrcl_service__{srv_suffix}_t *lwrcl_ffi_service_create__{srv_suffix}(lwrcl_node_t *node, const char *service_name, lwrcl_ffi_service_callback__{srv_suffix}_t callback, void *user_data);")
        lines.append(f"LWRCL_FFI_API void lwrcl_ffi_service_destroy__{srv_suffix}(lwrcl_service__{srv_suffix}_t *service);")
        lines.append(f"LWRCL_FFI_API lwrcl_client__{srv_suffix}_t *lwrcl_ffi_client_create__{srv_suffix}(lwrcl_node_t *node, const char *service_name);")
        lines.append(f"LWRCL_FFI_API void lwrcl_ffi_client_destroy__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client);")
        lines.append(f"LWRCL_FFI_API int lwrcl_ffi_client_wait_for_service__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client, int64_t timeout_ms);")
        lines.append(f"LWRCL_FFI_API int lwrcl_ffi_client_service_is_ready__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client);")
        lines.append(f"LWRCL_FFI_API lwrcl_future__{srv_suffix}_t *lwrcl_ffi_client_async_send_request__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client, const lwrcl_msg__{req_suffix}_t *request);")
        lines.append(f"LWRCL_FFI_API int lwrcl_ffi_future_wait_ms__{srv_suffix}(lwrcl_node_t *node, lwrcl_future__{srv_suffix}_t *future, int64_t timeout_ms);")
        lines.append(f"LWRCL_FFI_API int lwrcl_ffi_future_get__{srv_suffix}(lwrcl_future__{srv_suffix}_t *future, lwrcl_msg__{resp_suffix}_t *out_response);")
        lines.append(f"LWRCL_FFI_API void lwrcl_ffi_future_destroy__{srv_suffix}(lwrcl_future__{srv_suffix}_t *future);")
        lines.append("")

    lines.append("#ifdef __cplusplus")
    lines.append("}")
    lines.append("#endif")
    lines.append("")
    lines.append("#endif  // LWRCL_FFI_GENERATED_H_")
    lines.append("")
    return "\n".join(lines)


def generate_cpp(messages: List[MessageDef], services: List[ServiceDef]) -> str:
    lines: List[str] = []
    lines.append("// This file is generated. Do not edit.")
    lines.append("#include \"lwrcl_ffi.h\"")
    lines.append("#include \"lwrcl_ffi_internal.h\"")
    lines.append("")
    lines.append("#include <chrono>")
    lines.append("#include <cstdint>")
    lines.append("#include <cstdlib>")
    lines.append("#include <cstring>")
    lines.append("#include <exception>")
    lines.append("#include <future>")
    lines.append("#include <memory>")
    lines.append("#include <mutex>")
    lines.append("#include <string>")
    lines.append("")
    lines.append("#include \"lwrcl.hpp\"")
    lines.append("")
    seen_includes: Set[str] = set()
    for msg in messages:
        inc = f"{msg.pkg}/{msg.sub}/{msg.include_stem}.hpp"
        if inc not in seen_includes:
            seen_includes.add(inc)
            lines.append(f"#include \"{inc}\"")
    lines.append("")
    lines.append("using lwrcl_ffi_internal::clear_last_error;")
    lines.append("using lwrcl_ffi_internal::copy_string_to_out;")
    lines.append("using lwrcl_ffi_internal::set_last_error;")
    lines.append("")
    lines.append("namespace {")
    lines.append("template <typename ReqT, typename RespT>")
    lines.append("struct FfiServiceTrait {")
    lines.append("  using Request = ReqT;")
    lines.append("  using Response = RespT;")
    lines.append("};")
    lines.append("")
    lines.append("template <typename T, typename Handle>")
    lines.append("Handle *create_publisher_handle(lwrcl_node_t *node, const char *topic, const lwrcl::QoS &qos, const char *func_name)")
    lines.append("{")
    lines.append("  if (node == nullptr || !node->node) {")
    lines.append("    set_last_error(std::string(func_name) + \": node is null\");")
    lines.append("    return nullptr;")
    lines.append("  }")
    lines.append("  if (topic == nullptr || std::strlen(topic) == 0) {")
    lines.append("    set_last_error(std::string(func_name) + \": topic is required\");")
    lines.append("    return nullptr;")
    lines.append("  }")
    lines.append("  auto handle = std::make_unique<Handle>();")
    lines.append("  handle->publisher = node->node->create_publisher<T>(std::string(topic), qos);")
    lines.append("  return handle.release();")
    lines.append("}")
    lines.append("")
    lines.append("template <typename T, typename Handle, typename MsgHandle>")
    lines.append("Handle *create_subscription_handle(lwrcl_node_t *node, const char *topic, const lwrcl::QoS &qos, const char *func_name)")
    lines.append("{")
    lines.append("  if (node == nullptr || !node->node) {")
    lines.append("    set_last_error(std::string(func_name) + \": node is null\");")
    lines.append("    return nullptr;")
    lines.append("  }")
    lines.append("  if (topic == nullptr || std::strlen(topic) == 0) {")
    lines.append("    set_last_error(std::string(func_name) + \": topic is required\");")
    lines.append("    return nullptr;")
    lines.append("  }")
    lines.append("  auto state = std::make_shared<typename Handle::CallbackState>();")
    lines.append("  auto handle = std::make_unique<Handle>();")
    lines.append("  handle->cb_state = state;")
    lines.append("  handle->subscription = node->node->create_subscription<T>(")
    lines.append("      std::string(topic), qos, [state](std::shared_ptr<T> incoming) {")
    lines.append("        typename Handle::CallbackFn fn = nullptr;")
    lines.append("        void *ud = nullptr;")
    lines.append("        {")
    lines.append("          std::lock_guard<std::mutex> lock(state->mtx);")
    lines.append("          fn = state->callback;")
    lines.append("          ud = state->user_data;")
    lines.append("        }")
    lines.append("        if (fn && incoming) {")
    lines.append("          MsgHandle wrapper;")
    lines.append("          wrapper.msg = incoming;")
    lines.append("          fn(&wrapper, ud);")
    lines.append("        }")
    lines.append("      });")
    lines.append("  return handle.release();")
    lines.append("}")
    lines.append("")
    lines.append("template <typename Msg, typename Handle>")
    lines.append("Handle *create_message_handle()")
    lines.append("{")
    lines.append("  auto handle = std::make_unique<Handle>();")
    lines.append("  handle->msg = std::make_shared<Msg>();")
    lines.append("  return handle.release();")
    lines.append("}")
    lines.append("")
    lines.append("template <typename Msg, typename Handle>")
    lines.append("Handle *create_message_copy_handle(const Msg &value)")
    lines.append("{")
    lines.append("  auto handle = std::make_unique<Handle>();")
    lines.append("  handle->msg = std::make_shared<Msg>(value);")
    lines.append("  return handle.release();")
    lines.append("}")
    lines.append("")
    lines.append("template <typename Msg, typename Handle>")
    lines.append("void assign_message_from_handle(Msg &target, const Handle *value)")
    lines.append("{")
    lines.append("  if (value && value->msg) {")
    lines.append("    target = *(value->msg);")
    lines.append("  } else {")
    lines.append("    target = Msg();")
    lines.append("  }")
    lines.append("}")
    lines.append("}  // namespace")
    lines.append("")
    lines.append("extern \"C\" {")
    lines.append("")

    for msg in messages:
        suffix = msg_suffix(msg)
        msg_type = msg_cpp_type(msg)

        lines.append(f"struct lwrcl_msg__{suffix}_t {{")
        lines.append(f"  std::shared_ptr<{msg_type}> msg;")
        lines.append("};")
        lines.append("")

        if msg.sub == "msg":
            lines.append(f"struct lwrcl_publisher__{suffix}_t {{")
            lines.append(f"  std::shared_ptr<lwrcl::Publisher<{msg_type}>> publisher;")
            lines.append("};")
            lines.append("")
            lines.append(f"struct lwrcl_subscription__{suffix}_t {{")
            lines.append(f"  using CallbackFn = lwrcl_ffi_subscription_callback__{suffix}_t;")
            lines.append("  struct CallbackState {")
            lines.append("    std::mutex mtx;")
            lines.append("    CallbackFn callback = nullptr;")
            lines.append("    void *user_data = nullptr;")
            lines.append("  };")
            lines.append("  std::shared_ptr<CallbackState> cb_state;")
            lines.append(f"  std::shared_ptr<lwrcl::Subscription<{msg_type}>> subscription;")
            lines.append("};")
            lines.append("")

        lines.append(f"lwrcl_msg__{suffix}_t *lwrcl_ffi_msg_create__{suffix}(void)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append(f"    return create_message_handle<{msg_type}, lwrcl_msg__{suffix}_t>();")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  } catch (...) {")
        lines.append(f"    set_last_error(\"lwrcl_ffi_msg_create__{suffix}: unknown error\");")
        lines.append("  }")
        lines.append("  return nullptr;")
        lines.append("}")
        lines.append("")

        lines.append(f"void lwrcl_ffi_msg_destroy__{suffix}(lwrcl_msg__{suffix}_t *msg)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  delete msg;")
        lines.append("}")
        lines.append("")

        if msg.sub == "msg":
            lines.append(f"lwrcl_publisher__{suffix}_t *lwrcl_ffi_publisher_create__{suffix}(lwrcl_node_t *node, const char *topic, uint16_t depth)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append(f"    return create_publisher_handle<{msg_type}, lwrcl_publisher__{suffix}_t>(node, topic, lwrcl::QoS(depth), \"lwrcl_ffi_publisher_create__{suffix}\");")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_publisher_create__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return nullptr;")
            lines.append("}")
            lines.append("")

            lines.append(f"lwrcl_publisher__{suffix}_t *lwrcl_ffi_publisher_create_with_qos__{suffix}(lwrcl_node_t *node, const char *topic, const lwrcl_qos_t *qos)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append("    if (qos == nullptr || !qos->qos) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_publisher_create_with_qos__{suffix}: qos is null\");")
            lines.append("      return nullptr;")
            lines.append("    }")
            lines.append(f"    return create_publisher_handle<{msg_type}, lwrcl_publisher__{suffix}_t>(node, topic, *(qos->qos), \"lwrcl_ffi_publisher_create_with_qos__{suffix}\");")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_publisher_create_with_qos__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return nullptr;")
            lines.append("}")
            lines.append("")

            lines.append(f"void lwrcl_ffi_publisher_destroy__{suffix}(lwrcl_publisher__{suffix}_t *publisher)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  delete publisher;")
            lines.append("}")
            lines.append("")

            lines.append(f"int lwrcl_ffi_publisher_publish__{suffix}(lwrcl_publisher__{suffix}_t *publisher, const lwrcl_msg__{suffix}_t *msg)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append("    if (publisher == nullptr || !publisher->publisher) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_publisher_publish__{suffix}: publisher is null\");")
            lines.append("      return -1;")
            lines.append("    }")
            lines.append("    if (msg == nullptr || !msg->msg) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_publisher_publish__{suffix}: message is null\");")
            lines.append("      return -1;")
            lines.append("    }")
            lines.append("    publisher->publisher->publish(*msg->msg);")
            lines.append("    return 0;")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_publisher_publish__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return -1;")
            lines.append("}")
            lines.append("")

            lines.append(f"int32_t lwrcl_ffi_publisher_get_subscriber_count__{suffix}(lwrcl_publisher__{suffix}_t *publisher)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  if (publisher == nullptr || !publisher->publisher) return 0;")
            lines.append("  return publisher->publisher->get_subscriber_count();")
            lines.append("}")
            lines.append("")

            lines.append(f"lwrcl_subscription__{suffix}_t *lwrcl_ffi_subscription_create__{suffix}(lwrcl_node_t *node, const char *topic, uint16_t depth)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append(f"    return create_subscription_handle<{msg_type}, lwrcl_subscription__{suffix}_t, lwrcl_msg__{suffix}_t>(node, topic, lwrcl::QoS(depth), \"lwrcl_ffi_subscription_create__{suffix}\");")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_subscription_create__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return nullptr;")
            lines.append("}")
            lines.append("")

            lines.append(f"lwrcl_subscription__{suffix}_t *lwrcl_ffi_subscription_create_with_qos__{suffix}(lwrcl_node_t *node, const char *topic, const lwrcl_qos_t *qos)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append("    if (qos == nullptr || !qos->qos) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_subscription_create_with_qos__{suffix}: qos is null\");")
            lines.append("      return nullptr;")
            lines.append("    }")
            lines.append(f"    return create_subscription_handle<{msg_type}, lwrcl_subscription__{suffix}_t, lwrcl_msg__{suffix}_t>(node, topic, *(qos->qos), \"lwrcl_ffi_subscription_create_with_qos__{suffix}\");")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_subscription_create_with_qos__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return nullptr;")
            lines.append("}")
            lines.append("")

            lines.append(f"void lwrcl_ffi_subscription_destroy__{suffix}(lwrcl_subscription__{suffix}_t *subscription)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  if (subscription && subscription->cb_state) {")
            lines.append("    std::lock_guard<std::mutex> lock(subscription->cb_state->mtx);")
            lines.append("    subscription->cb_state->callback = nullptr;")
            lines.append("    subscription->cb_state->user_data = nullptr;")
            lines.append("  }")
            lines.append("  delete subscription;")
            lines.append("}")
            lines.append("")

            lines.append(f"int lwrcl_ffi_subscription_has_message__{suffix}(lwrcl_subscription__{suffix}_t *subscription)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append("    if (subscription == nullptr || !subscription->subscription) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_subscription_has_message__{suffix}: subscription is null\");")
            lines.append("      return 0;")
            lines.append("    }")
            lines.append("    return subscription->subscription->has_message() ? 1 : 0;")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_subscription_has_message__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return 0;")
            lines.append("}")
            lines.append("")

            lines.append(f"size_t lwrcl_ffi_subscription_get_message_count__{suffix}(lwrcl_subscription__{suffix}_t *subscription)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  if (subscription == nullptr || !subscription->subscription) return 0;")
            lines.append("  return subscription->subscription->get_message_count();")
            lines.append("}")
            lines.append("")

            lines.append(f"int32_t lwrcl_ffi_subscription_get_publisher_count__{suffix}(lwrcl_subscription__{suffix}_t *subscription)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  if (subscription == nullptr || !subscription->subscription) return 0;")
            lines.append("  return subscription->subscription->get_publisher_count();")
            lines.append("}")
            lines.append("")

            lines.append(f"int lwrcl_ffi_subscription_take__{suffix}(lwrcl_subscription__{suffix}_t *subscription, lwrcl_msg__{suffix}_t *out_msg)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  try {")
            lines.append("    if (subscription == nullptr || !subscription->subscription) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_subscription_take__{suffix}: subscription is null\");")
            lines.append("      return -1;")
            lines.append("    }")
            lines.append("    if (out_msg == nullptr || !out_msg->msg) {")
            lines.append(f"      set_last_error(\"lwrcl_ffi_subscription_take__{suffix}: out_msg is null\");")
            lines.append("      return -1;")
            lines.append("    }")
            lines.append(f"    std::shared_ptr<{msg_type}> msg;")
            lines.append("    if (!subscription->subscription->take(msg)) {")
            lines.append("      return 0;")
            lines.append("    }")
            lines.append("    *(out_msg->msg) = *msg;")
            lines.append("    return 1;")
            lines.append("  } catch (const std::exception &e) {")
            lines.append("    set_last_error(e.what());")
            lines.append("  } catch (...) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_subscription_take__{suffix}: unknown error\");")
            lines.append("  }")
            lines.append("  return -1;")
            lines.append("}")
            lines.append("")

            lines.append(f"void lwrcl_ffi_subscription_set_callback__{suffix}(lwrcl_subscription__{suffix}_t *subscription, lwrcl_ffi_subscription_callback__{suffix}_t callback, void *user_data)")
            lines.append("{")
            lines.append("  clear_last_error();")
            lines.append("  if (subscription == nullptr || !subscription->cb_state) {")
            lines.append(f"    set_last_error(\"lwrcl_ffi_subscription_set_callback__{suffix}: subscription is null\");")
            lines.append("    return;")
            lines.append("  }")
            lines.append("  std::lock_guard<std::mutex> lock(subscription->cb_state->mtx);")
            lines.append("  subscription->cb_state->callback = callback;")
            lines.append("  subscription->cb_state->user_data = user_data;")
            lines.append("}")
            lines.append("")

        for field in msg.fields:
            field_suffix = f"{suffix}__{field.name}"
            field_access = f"msg->msg->{field.name}"
            if field.is_sequence or field.is_array:
                lines.append(f"size_t lwrcl_ffi_msg_get__{field_suffix}_size(lwrcl_msg__{suffix}_t *msg)")
                lines.append("{")
                lines.append("  clear_last_error();")
                lines.append("  try {")
                lines.append("    if (msg == nullptr || !msg->msg) {")
                lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}_size: message is null\");")
                lines.append("      return 0;")
                lines.append("    }")
                lines.append(f"    return {field_access}.size();")
                lines.append("  } catch (const std::exception &e) {")
                lines.append("    set_last_error(e.what());")
                lines.append("  }")
                lines.append("  return 0;")
                lines.append("}")
                lines.append("")

                if field.is_sequence:
                    lines.append(f"void lwrcl_ffi_msg_resize__{field_suffix}(lwrcl_msg__{suffix}_t *msg, size_t size)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_resize__{field_suffix}: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append(f"    {field_access}.resize(size);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")

                if field.is_string:
                    lines.append(f"int lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, char **out_data, size_t *out_length)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}_at: message is null\");")
                    lines.append("      return -1;")
                    lines.append("    }")
                    lines.append(f"    const auto &value = {field_access}.at(index);")
                    lines.append(f"    return copy_string_to_out(value, out_data, out_length, \"lwrcl_ffi_msg_get__{field_suffix}_at\");")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return -1;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, const char *data, size_t length)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}_at: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append("    if (data == nullptr && length > 0) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}_at: data is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append(f"    {field_access}.at(index) = (length == 0) ? std::string() : std::string(data, length);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")

                elif field.is_primitive:
                    c_type = C_FFI_TYPES[field.base_type]
                    lines.append(f"{c_type} lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}_at: message is null\");")
                    lines.append("      return 0;")
                    lines.append("    }")
                    if field.base_type == "boolean":
                        lines.append(f"    return {field_access}.at(index) ? 1 : 0;")
                    else:
                        lines.append(f"    return {field_access}.at(index);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return 0;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, {c_type} value)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}_at: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    if field.base_type == "boolean":
                        lines.append(f"    {field_access}.at(index) = (value != 0);")
                    else:
                        lines.append(f"    {field_access}.at(index) = value;")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")
                else:
                    nested_suffix = f"{field.nested_pkg}__{field.nested_sub}__{field.nested_name}"
                    nested_type = f"{field.nested_pkg}::{field.nested_sub}::{field.nested_name}"
                    lines.append(f"lwrcl_msg__{nested_suffix}_t *lwrcl_ffi_msg_get__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}_at: message is null\");")
                    lines.append("      return nullptr;")
                    lines.append("    }")
                    lines.append(f"    const auto &value = {field_access}.at(index);")
                    lines.append(f"    return create_message_copy_handle<{nested_type}, lwrcl_msg__{nested_suffix}_t>(value);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return nullptr;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}_at(lwrcl_msg__{suffix}_t *msg, size_t index, const lwrcl_msg__{nested_suffix}_t *value)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}_at: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append(f"    assign_message_from_handle<{nested_type}, lwrcl_msg__{nested_suffix}_t>({field_access}.at(index), value);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")
            else:
                if field.is_string:
                    lines.append(f"int lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg, char **out_data, size_t *out_length)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}: message is null\");")
                    lines.append("      return -1;")
                    lines.append("    }")
                    lines.append(f"    const auto &value = {field_access};")
                    lines.append(f"    return copy_string_to_out(value, out_data, out_length, \"lwrcl_ffi_msg_get__{field_suffix}\");")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return -1;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, const char *data, size_t length)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append("    if (data == nullptr && length > 0) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}: data is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append(f"    msg->msg->{field.name} = (length == 0) ? std::string() : std::string(data, length);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")
                elif field.is_primitive:
                    c_type = C_FFI_TYPES[field.base_type]
                    lines.append(f"{c_type} lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}: message is null\");")
                    lines.append("      return 0;")
                    lines.append("    }")
                    if field.base_type == "boolean":
                        lines.append(f"    return msg->msg->{field.name} ? 1 : 0;")
                    elif field.is_enum:
                        lines.append(f"    return static_cast<{c_type}>(msg->msg->{field.name});")
                    else:
                        lines.append(f"    return msg->msg->{field.name};")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return 0;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, {c_type} value)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    if field.base_type == "boolean":
                        lines.append(f"    msg->msg->{field.name} = (value != 0);")
                    elif field.is_enum:
                        lines.append(f"    msg->msg->{field.name} = static_cast<decltype(msg->msg->{field.name})>(value);")
                    else:
                        lines.append(f"    msg->msg->{field.name} = value;")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")
                else:
                    nested_suffix = f"{field.nested_pkg}__{field.nested_sub}__{field.nested_name}"
                    nested_type = f"{field.nested_pkg}::{field.nested_sub}::{field.nested_name}"
                    lines.append(f"lwrcl_msg__{nested_suffix}_t *lwrcl_ffi_msg_get__{field_suffix}(lwrcl_msg__{suffix}_t *msg)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_get__{field_suffix}: message is null\");")
                    lines.append("      return nullptr;")
                    lines.append("    }")
                    lines.append(f"    const auto &value = msg->msg->{field.name};")
                    lines.append(f"    return create_message_copy_handle<{nested_type}, lwrcl_msg__{nested_suffix}_t>(value);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("  return nullptr;")
                    lines.append("}")
                    lines.append("")

                    lines.append(f"void lwrcl_ffi_msg_set__{field_suffix}(lwrcl_msg__{suffix}_t *msg, const lwrcl_msg__{nested_suffix}_t *value)")
                    lines.append("{")
                    lines.append("  clear_last_error();")
                    lines.append("  try {")
                    lines.append("    if (msg == nullptr || !msg->msg) {")
                    lines.append(f"      set_last_error(\"lwrcl_ffi_msg_set__{field_suffix}: message is null\");")
                    lines.append("      return;")
                    lines.append("    }")
                    lines.append(f"    assign_message_from_handle<{nested_type}, lwrcl_msg__{nested_suffix}_t>(msg->msg->{field.name}, value);")
                    lines.append("  } catch (const std::exception &e) {")
                    lines.append("    set_last_error(e.what());")
                    lines.append("  }")
                    lines.append("}")
                    lines.append("")

    for srv in services:
        srv_suffix = f"{srv.pkg}__srv__{srv.name}"
        req_suffix = msg_suffix(srv.request)
        resp_suffix = msg_suffix(srv.response)
        req_cpp = msg_cpp_type(srv.request)
        resp_cpp = msg_cpp_type(srv.response)
        trait_cpp = f"FfiServiceTrait<{req_cpp}, {resp_cpp}>"

        lines.append(f"struct lwrcl_service__{srv_suffix}_t {{")
        lines.append(f"  std::shared_ptr<lwrcl::Service<{trait_cpp}>> service;")
        lines.append("};")
        lines.append("")
        lines.append(f"struct lwrcl_client__{srv_suffix}_t {{")
        lines.append(f"  std::shared_ptr<lwrcl::Client<{trait_cpp}>> client;")
        lines.append("};")
        lines.append("")
        lines.append(f"struct lwrcl_future__{srv_suffix}_t {{")
        lines.append(f"  std::shared_future<std::shared_ptr<{resp_cpp}>> future;")
        lines.append("};")
        lines.append("")

        lines.append(f"lwrcl_service__{srv_suffix}_t *lwrcl_ffi_service_create__{srv_suffix}(lwrcl_node_t *node, const char *service_name, lwrcl_ffi_service_callback__{srv_suffix}_t callback, void *user_data)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (node == nullptr || !node->node) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_service_create__{srv_suffix}: node is null\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append("    if (service_name == nullptr || std::strlen(service_name) == 0) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_service_create__{srv_suffix}: service_name is required\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append("    if (callback == nullptr) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_service_create__{srv_suffix}: callback is null\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append(f"    auto handle = std::make_unique<lwrcl_service__{srv_suffix}_t>();")
        lines.append(f"    handle->service = node->node->create_service<{trait_cpp}>(")
        lines.append("        std::string(service_name),")
        lines.append(f"        [callback, user_data](std::shared_ptr<{req_cpp}> req, std::shared_ptr<{resp_cpp}> resp) {{")
        lines.append(f"          lwrcl_msg__{req_suffix}_t req_wrap{{req}};")
        lines.append(f"          lwrcl_msg__{resp_suffix}_t resp_wrap{{resp}};")
        lines.append("          callback(&req_wrap, &resp_wrap, user_data);")
        lines.append("        });")
        lines.append("    return handle.release();")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return nullptr;")
        lines.append("}")
        lines.append("")

        lines.append(f"void lwrcl_ffi_service_destroy__{srv_suffix}(lwrcl_service__{srv_suffix}_t *service)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  delete service;")
        lines.append("}")
        lines.append("")

        lines.append(f"lwrcl_client__{srv_suffix}_t *lwrcl_ffi_client_create__{srv_suffix}(lwrcl_node_t *node, const char *service_name)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (node == nullptr || !node->node) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_client_create__{srv_suffix}: node is null\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append("    if (service_name == nullptr || std::strlen(service_name) == 0) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_client_create__{srv_suffix}: service_name is required\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append(f"    auto handle = std::make_unique<lwrcl_client__{srv_suffix}_t>();")
        lines.append(f"    handle->client = node->node->create_client<{trait_cpp}>(std::string(service_name));")
        lines.append("    return handle.release();")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return nullptr;")
        lines.append("}")
        lines.append("")

        lines.append(f"void lwrcl_ffi_client_destroy__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  delete client;")
        lines.append("}")
        lines.append("")

        lines.append(f"int lwrcl_ffi_client_wait_for_service__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client, int64_t timeout_ms)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (client == nullptr || !client->client) return -1;")
        lines.append("    return client->client->wait_for_service(std::chrono::milliseconds(timeout_ms)) ? 1 : 0;")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return -1;")
        lines.append("}")
        lines.append("")

        lines.append(f"int lwrcl_ffi_client_service_is_ready__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  if (client == nullptr || !client->client) return 0;")
        lines.append("  return client->client->service_is_ready() ? 1 : 0;")
        lines.append("}")
        lines.append("")

        lines.append(f"lwrcl_future__{srv_suffix}_t *lwrcl_ffi_client_async_send_request__{srv_suffix}(lwrcl_client__{srv_suffix}_t *client, const lwrcl_msg__{req_suffix}_t *request)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (client == nullptr || !client->client || request == nullptr || !request->msg) {")
        lines.append(f"      set_last_error(\"lwrcl_ffi_client_async_send_request__{srv_suffix}: invalid client or request\");")
        lines.append("      return nullptr;")
        lines.append("    }")
        lines.append(f"    auto handle = std::make_unique<lwrcl_future__{srv_suffix}_t>();")
        lines.append(f"    auto req_copy = std::make_shared<{req_cpp}>(*request->msg);")
        lines.append("    handle->future = client->client->async_send_request(req_copy);")
        lines.append("    return handle.release();")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return nullptr;")
        lines.append("}")
        lines.append("")

        lines.append(f"int lwrcl_ffi_future_wait_ms__{srv_suffix}(lwrcl_node_t *node, lwrcl_future__{srv_suffix}_t *future, int64_t timeout_ms)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (node == nullptr || !node->node || future == nullptr) return -1;")
        lines.append("    auto rc = lwrcl::spin_until_future_complete(node->node, future->future, std::chrono::milliseconds(timeout_ms));")
        lines.append("    if (rc == lwrcl::SUCCESS) return 0;")
        lines.append("    if (rc == lwrcl::INTERRUPTED) return 1;")
        lines.append("    return 2;")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return -1;")
        lines.append("}")
        lines.append("")

        lines.append(f"int lwrcl_ffi_future_get__{srv_suffix}(lwrcl_future__{srv_suffix}_t *future, lwrcl_msg__{resp_suffix}_t *out_response)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  try {")
        lines.append("    if (future == nullptr || !future->future.valid() || out_response == nullptr || !out_response->msg) return -1;")
        lines.append("    auto resp = future->future.get();")
        lines.append("    if (!resp) return -1;")
        lines.append("    *(out_response->msg) = *resp;")
        lines.append("    return 0;")
        lines.append("  } catch (const std::exception &e) {")
        lines.append("    set_last_error(e.what());")
        lines.append("  }")
        lines.append("  return -1;")
        lines.append("}")
        lines.append("")

        lines.append(f"void lwrcl_ffi_future_destroy__{srv_suffix}(lwrcl_future__{srv_suffix}_t *future)")
        lines.append("{")
        lines.append("  clear_last_error();")
        lines.append("  delete future;")
        lines.append("}")
        lines.append("")

    lines.append("}  // extern \"C\"")
    lines.append("")
    return "\n".join(lines)


def generate_dart(messages: List[MessageDef], services: List[ServiceDef]) -> str:
    lines: List[str] = []
    lines.append("// This file is generated. Do not edit.")
    lines.append("import 'dart:convert';")
    lines.append("import 'dart:ffi';")
    lines.append("import 'dart:typed_data';")
    lines.append("")
    lines.append("import 'package:ffi/ffi.dart';")
    lines.append("import '../lwrcl.dart';")
    lines.append("")

    for msg in messages:
        suffix = msg_suffix(msg)
        class_name = dart_class_name(msg.pkg, msg.name)
        lines.append(f"class {class_name} extends MessageBase {{")
        lines.append(f"  {class_name}() : super(_create(), _destroy);")
        lines.append(f"  {class_name}._fromHandle(Pointer<Void> handle) : super.fromHandle(handle, _destroy);")
        lines.append("")
        lines.append(f"  static final MessageType type = MessageType('{msg.pkg}', '{msg.name}');")
        lines.append("")
        lines.append(f"  static final Pointer<Void> Function() _create = bindings.lookupFunction<Pointer<Void> Function(), Pointer<Void> Function()>('lwrcl_ffi_msg_create__{suffix}');")
        lines.append(f"  static final void Function(Pointer<Void>) _destroy = bindings.lookupFunction<Void Function(Pointer<Void>), void Function(Pointer<Void>)>('lwrcl_ffi_msg_destroy__{suffix}');")

        for field in msg.fields:
            field_suffix = f"{suffix}__{field.name}"
            if field.is_sequence or field.is_array:
                lines.append("")
                lines.append(f"  static final int Function(Pointer<Void>) _{field.name}Size = bindings.lookupFunction<UintPtr Function(Pointer<Void>), int Function(Pointer<Void>)>('lwrcl_ffi_msg_get__{field_suffix}_size');")
                if field.is_sequence:
                    lines.append(f"  static final void Function(Pointer<Void>, int) _{field.name}Resize = bindings.lookupFunction<Void Function(Pointer<Void>, UintPtr), void Function(Pointer<Void>, int)>('lwrcl_ffi_msg_resize__{field_suffix}');")
                if field.is_string:
                    lines.append(f"  static final int Function(Pointer<Void>, int, Pointer<Pointer<Uint8>>, Pointer<IntPtr>) _{field.name}GetAt = bindings.lookupFunction<Int32 Function(Pointer<Void>, UintPtr, Pointer<Pointer<Uint8>>, Pointer<IntPtr>), int Function(Pointer<Void>, int, Pointer<Pointer<Uint8>>, Pointer<IntPtr>)>('lwrcl_ffi_msg_get__{field_suffix}_at');")
                    lines.append(f"  static final void Function(Pointer<Void>, int, Pointer<Uint8>, int) _{field.name}SetAt = bindings.lookupFunction<Void Function(Pointer<Void>, UintPtr, Pointer<Uint8>, IntPtr), void Function(Pointer<Void>, int, Pointer<Uint8>, int)>('lwrcl_ffi_msg_set__{field_suffix}_at');")
                elif field.is_primitive:
                    ffi_type = DART_FFI_TYPES[field.base_type]
                    ffi_dart_type = DART_FFI_DART_TYPES[field.base_type]
                    lines.append(f"  static final {ffi_dart_type} Function(Pointer<Void>, int) _{field.name}GetAt = bindings.lookupFunction<{ffi_type} Function(Pointer<Void>, UintPtr), {ffi_dart_type} Function(Pointer<Void>, int)>('lwrcl_ffi_msg_get__{field_suffix}_at');")
                    lines.append(f"  static final void Function(Pointer<Void>, int, {ffi_dart_type}) _{field.name}SetAt = bindings.lookupFunction<Void Function(Pointer<Void>, UintPtr, {ffi_type}), void Function(Pointer<Void>, int, {ffi_dart_type})>('lwrcl_ffi_msg_set__{field_suffix}_at');")
                else:
                    lines.append(f"  static final Pointer<Void> Function(Pointer<Void>, int) _{field.name}GetAt = bindings.lookupFunction<Pointer<Void> Function(Pointer<Void>, UintPtr), Pointer<Void> Function(Pointer<Void>, int)>('lwrcl_ffi_msg_get__{field_suffix}_at');")
                    lines.append(f"  static final void Function(Pointer<Void>, int, Pointer<Void>) _{field.name}SetAt = bindings.lookupFunction<Void Function(Pointer<Void>, UintPtr, Pointer<Void>), void Function(Pointer<Void>, int, Pointer<Void>)>('lwrcl_ffi_msg_set__{field_suffix}_at');")

                dart_field_type = (
                    "String" if field.is_string else
                    DART_TYPES[field.base_type] if field.is_primitive else
                    dart_class_name(field.nested_pkg, field.nested_name)
                )
                lines.append("")
                lines.append(f"  List<{dart_field_type}> get {field.name} {{")
                lines.append(f"    final size = _{field.name}Size(handle);")
                lines.append(f"    throwIfLastError('get {field.name} size');")
                lines.append(f"    final list = <{dart_field_type}>[];")
                lines.append("    for (var i = 0; i < size; i++) {")
                if field.is_string:
                    lines.append("      final outData = calloc<Pointer<Uint8>>();")
                    lines.append("      final outLen = calloc<IntPtr>();")
                    lines.append("      try {")
                    lines.append(f"        final result = _{field.name}GetAt(handle, i, outData, outLen);")
                    lines.append("        if (result < 0) {")
                    lines.append(f"          throwIfLastError('get {field.name}');")
                    lines.append("        }")
                    lines.append("        final length = outLen.value;")
                    lines.append("        if (length == 0 || outData.value.address == 0) {")
                    lines.append("          list.add('');")
                    lines.append("        } else {")
                    lines.append("          final bytes = outData.value.asTypedList(length);")
                    lines.append("          list.add(utf8.decode(bytes, allowMalformed: true));")
                    lines.append("          bindings.bytesFree(outData.value);")
                    lines.append("        }")
                    lines.append("      } finally {")
                    lines.append("        calloc.free(outData);")
                    lines.append("        calloc.free(outLen);")
                    lines.append("      }")
                elif field.is_primitive:
                    if field.base_type == "boolean":
                        lines.append(f"      final value = _{field.name}GetAt(handle, i);")
                        lines.append(f"      throwIfLastError('get {field.name}');")
                        lines.append("      list.add(value != 0);")
                    else:
                        lines.append(f"      final value = _{field.name}GetAt(handle, i);")
                        lines.append(f"      throwIfLastError('get {field.name}');")
                        lines.append("      list.add(value);")
                else:
                    nested_class = dart_class_name(field.nested_pkg, field.nested_name)
                    lines.append(f"      final ptr = _{field.name}GetAt(handle, i);")
                    lines.append("      if (ptr.address == 0) {")
                    lines.append(f"        throwIfLastError('get {field.name}');")
                    lines.append("      }")
                    lines.append(f"      list.add({nested_class}._fromHandle(ptr));")
                lines.append("    }")
                lines.append("    return list;")
                lines.append("  }")
                lines.append("")
                lines.append(f"  set {field.name}(List<{dart_field_type}> value) {{")
                if field.is_sequence:
                    lines.append(f"    _{field.name}Resize(handle, value.length);")
                    lines.append(f"    throwIfLastError('resize {field.name}');")
                else:
                    lines.append(f"    if (value.length != {field.array_len}) {{")
                    lines.append(f"      throw LwrclException('expected {field.array_len} items for {field.name}');")
                    lines.append("    }")
                lines.append("    for (var i = 0; i < value.length; i++) {")
                if field.is_string:
                    lines.append("      final units = utf8.encode(value[i]);")
                    lines.append("      final buffer = malloc<Uint8>(units.length + 1);")
                    lines.append("      try {")
                    lines.append("        buffer.asTypedList(units.length).setAll(0, units);")
                    lines.append("        buffer[units.length] = 0;")
                    lines.append(f"        _{field.name}SetAt(handle, i, buffer, units.length);")
                    lines.append(f"        throwIfLastError('set {field.name}');")
                    lines.append("      } finally {")
                    lines.append("        malloc.free(buffer);")
                    lines.append("      }")
                elif field.is_primitive:
                    if field.base_type == "boolean":
                        lines.append(f"      _{field.name}SetAt(handle, i, value[i] ? 1 : 0);")
                    else:
                        lines.append(f"      _{field.name}SetAt(handle, i, value[i]);")
                    lines.append(f"      throwIfLastError('set {field.name}');")
                else:
                    lines.append(f"      _{field.name}SetAt(handle, i, value[i].handle);")
                    lines.append(f"      throwIfLastError('set {field.name}');")
                lines.append("    }")
                lines.append("  }")
            else:
                lines.append("")
                if field.is_string:
                    lines.append(f"  static final int Function(Pointer<Void>, Pointer<Pointer<Uint8>>, Pointer<IntPtr>) _{field.name}Get = bindings.lookupFunction<Int32 Function(Pointer<Void>, Pointer<Pointer<Uint8>>, Pointer<IntPtr>), int Function(Pointer<Void>, Pointer<Pointer<Uint8>>, Pointer<IntPtr>)>('lwrcl_ffi_msg_get__{field_suffix}');")
                    lines.append(f"  static final void Function(Pointer<Void>, Pointer<Uint8>, int) _{field.name}Set = bindings.lookupFunction<Void Function(Pointer<Void>, Pointer<Uint8>, IntPtr), void Function(Pointer<Void>, Pointer<Uint8>, int)>('lwrcl_ffi_msg_set__{field_suffix}');")
                    lines.append("")
                    lines.append(f"  String get {field.name} {{")
                    lines.append("    final outData = calloc<Pointer<Uint8>>();")
                    lines.append("    final outLen = calloc<IntPtr>();")
                    lines.append("    try {")
                    lines.append(f"      final result = _{field.name}Get(handle, outData, outLen);")
                    lines.append("      if (result < 0) {")
                    lines.append(f"        throwIfLastError('get {field.name}');")
                    lines.append("      }")
                    lines.append("      final length = outLen.value;")
                    lines.append("      if (length == 0 || outData.value.address == 0) {")
                    lines.append("        return '';")
                    lines.append("      }")
                    lines.append("      final bytes = outData.value.asTypedList(length);")
                    lines.append("      final text = utf8.decode(bytes, allowMalformed: true);")
                    lines.append("      bindings.bytesFree(outData.value);")
                    lines.append("      return text;")
                    lines.append("    } finally {")
                    lines.append("      calloc.free(outData);")
                    lines.append("      calloc.free(outLen);")
                    lines.append("    }")
                    lines.append("  }")
                    lines.append("")
                    lines.append(f"  set {field.name}(String value) {{")
                    lines.append("    final units = utf8.encode(value);")
                    lines.append("    final buffer = malloc<Uint8>(units.length + 1);")
                    lines.append("    try {")
                    lines.append("      buffer.asTypedList(units.length).setAll(0, units);")
                    lines.append("      buffer[units.length] = 0;")
                    lines.append(f"      _{field.name}Set(handle, buffer, units.length);")
                    lines.append(f"      throwIfLastError('set {field.name}');")
                    lines.append("    } finally {")
                    lines.append("      malloc.free(buffer);")
                    lines.append("    }")
                    lines.append("  }")
                elif field.is_primitive:
                    ffi_type = DART_FFI_TYPES[field.base_type]
                    ffi_dart_type = DART_FFI_DART_TYPES[field.base_type]
                    lines.append(f"  static final {ffi_dart_type} Function(Pointer<Void>) _{field.name}Get = bindings.lookupFunction<{ffi_type} Function(Pointer<Void>), {ffi_dart_type} Function(Pointer<Void>)>('lwrcl_ffi_msg_get__{field_suffix}');")
                    lines.append(f"  static final void Function(Pointer<Void>, {ffi_dart_type}) _{field.name}Set = bindings.lookupFunction<Void Function(Pointer<Void>, {ffi_type}), void Function(Pointer<Void>, {ffi_dart_type})>('lwrcl_ffi_msg_set__{field_suffix}');")
                    lines.append("")
                    lines.append(f"  {DART_TYPES[field.base_type]} get {field.name} {{")
                    lines.append(f"    final value = _{field.name}Get(handle);")
                    lines.append(f"    throwIfLastError('get {field.name}');")
                    if field.base_type == "boolean":
                        lines.append("    return value != 0;")
                    else:
                        lines.append("    return value;")
                    lines.append("  }")
                    lines.append("")
                    lines.append(f"  set {field.name}({DART_TYPES[field.base_type]} value) {{")
                    if field.base_type == "boolean":
                        lines.append(f"    _{field.name}Set(handle, value ? 1 : 0);")
                    else:
                        lines.append(f"    _{field.name}Set(handle, value);")
                    lines.append(f"    throwIfLastError('set {field.name}');")
                    lines.append("  }")
                else:
                    nested_class = dart_class_name(field.nested_pkg, field.nested_name)
                    lines.append(f"  static final Pointer<Void> Function(Pointer<Void>) _{field.name}Get = bindings.lookupFunction<Pointer<Void> Function(Pointer<Void>), Pointer<Void> Function(Pointer<Void>)>('lwrcl_ffi_msg_get__{field_suffix}');")
                    lines.append(f"  static final void Function(Pointer<Void>, Pointer<Void>) _{field.name}Set = bindings.lookupFunction<Void Function(Pointer<Void>, Pointer<Void>), void Function(Pointer<Void>, Pointer<Void>)>('lwrcl_ffi_msg_set__{field_suffix}');")
                    lines.append("")
                    lines.append(f"  {nested_class} get {field.name} {{")
                    lines.append(f"    final ptr = _{field.name}Get(handle);")
                    lines.append("    if (ptr.address == 0) {")
                    lines.append(f"      throwIfLastError('get {field.name}');")
                    lines.append("    }")
                    lines.append(f"    return {nested_class}._fromHandle(ptr);")
                    lines.append("  }")
                    lines.append("")
                    lines.append(f"  set {field.name}({nested_class} value) {{")
                    lines.append(f"    _{field.name}Set(handle, value.handle);")
                    lines.append(f"    throwIfLastError('set {field.name}');")
                    lines.append("  }")

        lines.append("}")
        lines.append("")

    for srv in services:
        class_name = f"{snake_to_pascal(srv.pkg)}{srv.name}Service"
        lines.append(f"class {class_name} {{")
        lines.append(f"  static final ServiceType type = ServiceType('{srv.pkg}', '{srv.name}');")
        lines.append("}")
        lines.append("")

    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate lwrcl FFI bindings for all ROS 2 messages and services")
    parser.add_argument("--idl-root", required=True, help="Path to ros-data-types-for-fastdds/src")
    parser.add_argument("--out-h", required=True, help="Output header path")
    parser.add_argument("--out-cpp", required=True, help="Output C++ source path")
    parser.add_argument("--out-dart", required=False, help="Output Dart bindings path")
    args = parser.parse_args()

    idl_root = Path(args.idl_root).resolve()
    if not idl_root.exists():
        raise SystemExit(
            "IDL root not found: "
            f"{idl_root}\n"
            "Hint: run `git submodule update --init --recursive` and verify the path "
            "`lwrcl/data_types/src/ros-data-types-for-fastdds/src` exists."
        )

    messages, services = find_messages_and_services(idl_root)
    if not messages:
        raise SystemExit(
            "No message IDL files found under: "
            f"{idl_root}\n"
            "Hint: ensure the ros-data-types-for-fastdds submodule is initialized "
            "and contains `msg/*.idl` files."
        )

    out_h = Path(args.out_h)
    out_cpp = Path(args.out_cpp)
    out_h.parent.mkdir(parents=True, exist_ok=True)
    out_cpp.parent.mkdir(parents=True, exist_ok=True)

    out_h.write_text(generate_header(messages, services), encoding="utf-8")
    out_cpp.write_text(generate_cpp(messages, services), encoding="utf-8")

    if args.out_dart:
        out_dart = Path(args.out_dart)
        out_dart.parent.mkdir(parents=True, exist_ok=True)
        out_dart.write_text(generate_dart(messages, services), encoding="utf-8")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
