#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
expose_idl_members.py

Post-process IDL-generated C++ code (Fast-DDS v2/v3+Gen v4, CycloneDDS) so that
struct members are exposed as plain public members rather than via "()" accessors.

After this patcher runs, standard ROS 2 C++ code works directly:

    msg->header.stamp.sec = 1;
    msg->header.frame_id  = "x";

The patcher is idempotent: running it again on already-patched code is a no-op.

Usage:
    expose_idl_members.py --mode {fastdds,cyclonedds} <directory> [<directory> ...]

  --mode fastdds      Patch fastddsgen output:
                        v4: *_fastdds.hpp / *.hpp + *CdrAux.ipp / *PubSubTypes.* / *TypeObjectSupport.*
                        v2: *.h (skips *PubSubTypes.h) + matching *.cxx
  --mode cyclonedds   Patch cyclonedds idlc -l cxx output:
                        *_cyclone.hpp
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, Set, Tuple


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _find_matching_brace(text: str, open_pos: int) -> int:
    """Return the index of the '}' matching the '{' at open_pos, or -1."""
    assert text[open_pos] == '{'
    depth = 0
    i = open_pos
    n = len(text)
    in_string = False
    in_char = False
    in_line_comment = False
    in_block_comment = False
    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ''
        if in_line_comment:
            if c == '\n':
                in_line_comment = False
            i += 1
            continue
        if in_block_comment:
            if c == '*' and nxt == '/':
                in_block_comment = False
                i += 2
                continue
            i += 1
            continue
        if in_string:
            if c == '\\':
                i += 2
                continue
            if c == '"':
                in_string = False
            i += 1
            continue
        if in_char:
            if c == '\\':
                i += 2
                continue
            if c == "'":
                in_char = False
            i += 1
            continue
        if c == '/' and nxt == '/':
            in_line_comment = True
            i += 2
            continue
        if c == '/' and nxt == '*':
            in_block_comment = True
            i += 2
            continue
        if c == '"':
            in_string = True
            i += 1
            continue
        if c == "'":
            in_char = True
            i += 1
            continue
        if c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return -1


def _strip_doc_comment_before(text: str, pos: int) -> int:
    """If a /*! ... */ block (with surrounding whitespace) ends just before
    pos, return the index where it starts; otherwise return pos."""
    m = re.search(r'/\*!(?:(?!\*/).)*\*/\s*\Z', text[:pos], re.DOTALL)
    if m:
        return m.start()
    return pos


def _strip_comments(text: str) -> str:
    """Remove C/C++ comments. Used only for scanning, never for rewriting."""
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.DOTALL)
    text = re.sub(r'//[^\n]*', '', text)
    return text


# ---------------------------------------------------------------------------
# Fast-DDS (supports both Fast-DDS-Gen v2 *.h/*.cxx and v4 *.hpp/*CdrAux.ipp)
# ---------------------------------------------------------------------------

# Field declaration inside the trailing private: block of a fastddsgen header.
# Handles v2 (`int32_t m_sec;`) and v4 (`int32_t m_sec{0};` / `std::array<double, 9> m_K{0.0};`).
_FASTDDS_FIELD_RE = re.compile(
    r'^\s*((?:::)?[\w:<>,\s\*]+?)\s+m_(\w+)\s*(?:\{[^;]*\}|=\s*[^;]*)?;\s*$',
    re.MULTILINE,
)


def _remove_fastdds_accessors(body: str, field_names: List[str]) -> str:
    """Remove both declaration-only (v2, ending in ';') and inline (v4, ending
    in '{ ... }') eProsima_user_DllExport accessor methods for each field."""
    for name in field_names:
        sig_re = re.compile(
            r'eProsima_user_DllExport\s+[^;{}]*?\b' + re.escape(name) +
            r'\s*\([^;{}]*?\)\s*(?:const\s*)?(?:noexcept\s*)?',
            re.DOTALL,
        )
        out: List[str] = []
        pos = 0
        n = len(body)
        while True:
            m = sig_re.search(body, pos)
            if not m:
                break
            after_sig = m.end()
            while after_sig < n and body[after_sig] in ' \t\r\n':
                after_sig += 1
            if after_sig >= n:
                break
            if body[after_sig] == ';':
                end_pos = after_sig + 1
            elif body[after_sig] == '{':
                brace_close = _find_matching_brace(body, after_sig)
                if brace_close < 0:
                    break
                end_pos = brace_close + 1
            else:
                out.append(body[pos:m.end()])
                pos = m.end()
                continue
            start_pos = _strip_doc_comment_before(body, m.start())
            out.append(body[pos:start_pos])
            while end_pos < n and body[end_pos] in ' \t':
                end_pos += 1
            if end_pos < n and body[end_pos] == '\r':
                end_pos += 1
            if end_pos < n and body[end_pos] == '\n':
                end_pos += 1
            pos = end_pos
        out.append(body[pos:])
        body = ''.join(out)
    return body


def _patch_fastdds_class_body(body: str) -> Tuple[str, List[str]]:
    """Patch a single class body. Returns (new_body, field_names)."""
    # Locate the LAST `private:` label inside the class body — that is where
    # fastddsgen places the data members.
    priv_match = None
    for m in re.finditer(r'(?m)^\s*private\s*:\s*$', body):
        priv_match = m
    if priv_match is None:
        return body, []
    priv_section = body[priv_match.end():]

    fields = _FASTDDS_FIELD_RE.findall(priv_section)
    field_names = [name for _, name in fields]
    if not field_names:
        return body, []

    # 1) Remove accessor declarations/definitions (v2 ';' and v4 '{ ... }').
    new_body = _remove_fastdds_accessors(body, field_names)

    # 2) Locate the LAST `private:` label again (offsets shifted after step 1).
    last_priv = list(re.finditer(r'(?m)^(\s*)private(\s*:\s*)$', new_body))
    if not last_priv:
        return body, []
    m = last_priv[-1]
    methods_part = new_body[:m.start()]
    members_part = new_body[m.end():]

    # 3) In methods_part (inline v4 ctors/operators), qualify bare `m_<name>`
    #    with `this-><name>` so parameter `x` never shadows field `x`, while
    #    qualified `x.m_<name>` becomes `x.<name>`.
    for name in field_names:
        methods_part = re.sub(r'(\.|->)m_' + re.escape(name) + r'\b', r'\1' + name, methods_part)
        methods_part = re.sub(r'\bm_' + re.escape(name) + r'\b', 'this->' + name, methods_part)

    # 4) In members_part (member declarations), rename `m_<name>` -> `<name>`.
    for name in field_names:
        members_part = re.sub(r'\bm_' + re.escape(name) + r'\b', name, members_part)

    new_body = methods_part + m.group(1) + 'public' + m.group(2) + members_part
    return new_body, field_names


def _patch_fastdds_header(path: Path) -> List[Tuple[str, List[str]]]:
    """Patch all classes in a fastddsgen *.h / *_fastdds.hpp / *.hpp file."""
    text = path.read_text()
    results: List[Tuple[str, List[str]]] = []

    pos = 0
    while True:
        stripped_tail = _strip_comments(text[pos:])
        cm = re.search(r'\bclass\s+(\w+)\b[^{;]*\{', stripped_tail)
        if not cm:
            break
        class_name = cm.group(1)
        cm_orig = re.search(
            r'\bclass\s+' + re.escape(class_name) + r'\b[^{;]*\{', text[pos:]
        )
        if not cm_orig:
            break
        body_open = pos + cm_orig.end() - 1
        body_close = _find_matching_brace(text, body_open)
        if body_close < 0:
            break

        body = text[body_open + 1: body_close]
        new_body, field_names = _patch_fastdds_class_body(body)
        if field_names:
            text = text[:body_open + 1] + new_body + text[body_close:]
            body_close = body_open + 1 + len(new_body)
            results.append((class_name, field_names))
        pos = body_close + 1

    if results:
        path.write_text(text)
    return results


def _patch_fastdds_cxx(path: Path, class_name: str, field_names: List[str]) -> None:
    """Patch a matching Fast-DDS-Gen v2 *.cxx file."""
    if not path.exists():
        return
    text = path.read_text()
    original = text

    for name in field_names:
        sig_re = re.compile(
            r'(?:[\w:<>,\s\*&]+?)\s+'
            r'(?:\w+::)*' + re.escape(class_name) + r'::' + re.escape(name) +
            r'\s*\(',
        )
        out: List[str] = []
        pos = 0
        while True:
            m = sig_re.search(text, pos)
            if not m:
                break
            paren_close = text.find(')', m.end())
            if paren_close < 0:
                break
            brace_open = text.find('{', paren_close)
            if brace_open < 0:
                break
            brace_close = _find_matching_brace(text, brace_open)
            if brace_close < 0:
                break
            start = _strip_doc_comment_before(text, m.start())
            out.append(text[pos:start])
            after = brace_close + 1
            while after < len(text) and text[after] in '\r\n':
                after += 1
            pos = after
        out.append(text[pos:])
        text = ''.join(out)

    for name in field_names:
        text = re.sub(r'(\.|->)m_' + re.escape(name) + r'\b', r'\1' + name, text)
        text = re.sub(r'\bm_' + re.escape(name) + r'\b', 'this->' + name, text)

    for name in field_names:
        text = re.sub(r'(\bdata(?:\.|->))' + re.escape(name) + r'\(\)', r'\g<1>' + name, text)

    if text != original:
        path.write_text(text)


def _is_fastdds_candidate_header(h: Path) -> bool:
    name = h.name
    if name.endswith(('PubSubTypes.h', 'PubSubTypes.hpp',
                      'CdrAux.hpp', 'TypeObjectSupport.hpp',
                      '_cyclone.hpp')):
        return False
    if h.suffix == '.h':
        return True
    if h.suffix == '.hpp':
        # Fast-DDS-Gen v4 headers (either renamed *_fastdds.hpp or raw PascalCase *.hpp)
        if name.endswith('_fastdds.hpp'):
            return True
        stem = h.stem
        if any(c.isupper() for c in stem):
            return True
    return False


def patch_fastdds_dir(root: Path) -> int:
    n_patched = 0
    class_to_fields: Dict[str, Set[str]] = {}
    all_fields: Set[str] = set()

    candidates: List[Path] = []
    for ext in ('*.h', '*.hpp'):
        for h in root.rglob(ext):
            if _is_fastdds_candidate_header(h):
                candidates.append(h)

    for h in sorted(set(candidates)):
        try:
            class_results = _patch_fastdds_header(h)
            if not class_results:
                continue
            cxx = h.with_suffix('.cxx')
            for class_name, field_names in class_results:
                _patch_fastdds_cxx(cxx, class_name, field_names)
                class_to_fields.setdefault(class_name, set()).update(field_names)
                all_fields.update(field_names)
            n_patched += 1
            print(f"[expose_idl_members] FastDDS patched: {h}")
        except Exception as e:  # noqa: BLE001
            print(f"[expose_idl_members] WARN: failed on {h}: {e}", file=sys.stderr)

    # Second pass: rewrite companion files (PubSubTypes, CdrAux.ipp, TypeObjectSupport, etc.)
    if class_to_fields:
        targets: List[Path] = []
        for ext in ('*.h', '*.hpp', '*.ipp', '*.cxx', '*.cpp'):
            targets.extend(root.rglob(ext))
        for t in sorted(set(targets)):
            try:
                txt = t.read_text()
            except Exception:
                continue
            new = txt
            for cname, fields in class_to_fields.items():
                for f in fields:
                    new = re.sub(
                        r'\b' + re.escape(cname) + r'::m_' + re.escape(f) + r'\b',
                        cname + '::' + f,
                        new,
                    )
            for f in all_fields:
                new = re.sub(
                    r'(\bdata(?:->|\.))m_' + re.escape(f) + r'\b',
                    r'\g<1>' + f,
                    new,
                )
                # Fast-DDS-Gen v4 *CdrAux.ipp serializes via `data.<field>()`
                # and default-initializes in deserialize() via `data.<field>(expr);`
                new = re.sub(
                    r'(\bdata(?:->|\.))' + re.escape(f) + r'\(\)',
                    r'\g<1>' + f,
                    new,
                )
                new = re.sub(
                    r'^([ \t]*\bdata(?:->|\.))' + re.escape(f) + r'\(([^\n;]+)\);\s*$',
                    r'\g<1>' + f + r' = \2;',
                    new,
                    flags=re.MULTILINE,
                )
            if new != txt:
                t.write_text(new)

    # Ensure *CdrAux.ipp default-initialization setter calls (`data.field(expr);`)
    # are also patched even if headers were already patched in a prior run.
    for t in sorted(set(root.rglob('*CdrAux.ipp'))):
        try:
            txt = t.read_text()
        except Exception:
            continue
        new = re.sub(
            r'^([ \t]*\bdata(?:->|\.))([A-Za-z_]\w*)\(([^\n;]+)\);\s*$',
            r'\g<1>\2 = \3;',
            txt,
            flags=re.MULTILINE,
        )
        if new != txt:
            t.write_text(new)
    return n_patched


# ---------------------------------------------------------------------------
# CycloneDDS (idlc -l cxx)
# ---------------------------------------------------------------------------

_CYCLONE_FIELD_RE = re.compile(
    r'^\s*((?:::)?[\w:<>,\s\*]+?)\s+(\w+)_\s*(?:=[^;]*)?;\s*$',
    re.MULTILINE,
)


def _patch_cyclonedds_file(path: Path) -> List[str]:
    text = path.read_text()
    original = text

    all_field_names: List[str] = []
    pos = 0
    while True:
        cm_orig = re.search(r'\bclass\s+(\w+)\b[^{;]*\{', text[pos:])
        if not cm_orig:
            break
        body_open = pos + cm_orig.end() - 1
        body_close = _find_matching_brace(text, body_open)
        if body_close < 0:
            break

        body = text[body_open + 1: body_close]
        new_body, field_names = _patch_cyclonedds_class_body(body)
        all_field_names.extend(field_names)
        text = text[:body_open + 1] + new_body + text[body_close:]
        body_close = body_open + 1 + len(new_body)
        pos = body_close + 1

    _RECEIVERS = r'(?:instance|_other|_val_)'
    for name in all_field_names:
        text = re.sub(
            r'(\b' + _RECEIVERS + r'(?:->|\.))' + re.escape(name) + r'\(\)',
            r'\g<1>' + name,
            text,
        )
        text = re.sub(
            r'(\b' + _RECEIVERS + r'(?:->|\.))' + re.escape(name) + r'_\b',
            r'\g<1>' + name,
            text,
        )

    if text != original:
        path.write_text(text)
    return all_field_names


def _patch_cyclonedds_class_body(body: str) -> Tuple[str, List[str]]:
    priv_iter = list(re.finditer(r'(?m)^(\s*)private(\s*:\s*)$', body))
    if not priv_iter:
        return body, []
    priv_match = priv_iter[0]
    after_priv = body[priv_match.end():]
    nxt = re.search(r'(?m)^\s*(public|protected|private)\s*:\s*$', after_priv)
    section = after_priv[: nxt.start()] if nxt else after_priv

    fields = _CYCLONE_FIELD_RE.findall(section)
    field_names = [name for _, name in fields]
    if not field_names:
        return body, []

    new_body = body

    for name in field_names:
        accessor_re = re.compile(
            r'^[ \t]*(?:'
            r'[\w:<>\*&][\w:<>\s\*&,]*\s+' + re.escape(name) + r'\s*\(\s*\)\s*(?:const\s*)?'
            r'|'
            r'void\s+' + re.escape(name) + r'\s*\([^)]*\)\s*'
            r')\{[^}]*\}\s*\n',
            re.MULTILINE,
        )
        new_body = accessor_re.sub('', new_body)

    m2 = re.search(r'(?m)^(\s*)private(\s*:\s*)$', new_body)
    if m2:
        new_body = new_body[:m2.start()] + m2.group(1) + 'public' + m2.group(2) + new_body[m2.end():]

    for name in field_names:
        new_body = re.sub(r'\b' + re.escape(name) + r'_\b', name, new_body)

    return new_body, field_names


def patch_cyclonedds_dir(root: Path) -> int:
    n_patched = 0
    all_field_names: Set[str] = set()
    for h in root.rglob('*_cyclone.hpp'):
        try:
            names = _patch_cyclonedds_file(h)
            if names:
                all_field_names.update(names)
                n_patched += 1
                print(f"[expose_idl_members] CycloneDDS patched: {h}")
        except Exception as e:  # noqa: BLE001
            print(f"[expose_idl_members] WARN: failed on {h}: {e}", file=sys.stderr)

    # Patch companion .cpp files (CycloneDDS v11+ operator<< calls rhs.<field>())
    for cpp in root.rglob('*.cpp'):
        try:
            txt = cpp.read_text()
        except Exception:
            continue
        new = txt
        if all_field_names:
            for name in all_field_names:
                new = re.sub(
                    r'(\brhs\.)' + re.escape(name) + r'\(\)',
                    r'\g<1>' + name,
                    new,
                )
        else:
            new = re.sub(
                r'(\brhs\.)([A-Za-z_]\w*)\(\)',
                r'\g<1>\2',
                new,
            )
        if new != txt:
            cpp.write_text(new)
    return n_patched


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main(argv: List[str]) -> int:
    parser = argparse.ArgumentParser(
        description='Expose IDL-generated DDS class members as ROS 2-style public fields.',
    )
    parser.add_argument(
        '--mode', required=True, choices=('fastdds', 'cyclonedds'),
        help='Which generator output to patch.',
    )
    parser.add_argument(
        'roots', nargs='+', type=Path,
        help='One or more directories to walk.',
    )
    args = parser.parse_args(argv)

    total = 0
    for root in args.roots:
        if not root.is_dir():
            print(f"[expose_idl_members] WARN: not a directory: {root}", file=sys.stderr)
            continue
        if args.mode == 'fastdds':
            total += patch_fastdds_dir(root)
        else:
            total += patch_cyclonedds_dir(root)
    print(f"[expose_idl_members] done. patched {total} file(s).")
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1:]))
